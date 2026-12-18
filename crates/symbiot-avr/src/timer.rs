//! Timer/counters 0, 1 and 2 in normal mode, and the interrupt flags they raise.
//!
//! Each timer counts prescaled CPU cycles from `TCNTn`, raises `OCFnA`/`OCFnB`
//! when the count matches the compare register, and raises `TOVn` on wrap.
//! Compare flags are raised before the count advances, and a flag whose enable
//! bit in `TIMSKn` is set is a pending interrupt, resolved to the lowest vector.
//! Waveform generation modes, compare output pins, input capture and external
//! clock inputs are not modelled.

use crate::cpu::Cpu;

/// One timer/counter's fixed ATmega328P register map and interrupt vectors.
struct TimerSpec {
    sixteen: bool,
    prescale: fn(u8) -> u32,
    tccrb: u16,
    tcnt: u16,
    ocra: u16,
    ocrb: u16,
    tifr: u16,
    timsk: u16,
    compa: u16,
    compb: u16,
    ovf: u16,
}

impl TimerSpec {
    fn sources(&self) -> [(u8, u16); 3] {
        [(OCFA, self.compa), (OCFB, self.compb), (TOV, self.ovf)]
    }
}

/// Timer0 and Timer1 share the ATmega328P prescaler table; `6` and `7` select
/// external clock pins, which have no clock source here, so they stop the timer.
fn prescale_timer01(cs: u8) -> u32 {
    match cs & 0x07 {
        1 => 1,
        2 => 8,
        3 => 64,
        4 => 256,
        5 => 1024,
        _ => 0,
    }
}

/// Timer2 has its own table: `/32` and `/128` replace `/256` and `/1024`.
fn prescale_timer2(cs: u8) -> u32 {
    match cs & 0x07 {
        1 => 1,
        2 => 8,
        3 => 32,
        4 => 64,
        5 => 128,
        6 => 256,
        7 => 1024,
        _ => 0,
    }
}

const TIMERS: [TimerSpec; 3] = [
    TimerSpec {
        sixteen: false,
        prescale: prescale_timer01,
        tccrb: 0x45,
        tcnt: 0x46,
        ocra: 0x47,
        ocrb: 0x48,
        tifr: 0x35,
        timsk: 0x6e,
        compa: 14,
        compb: 15,
        ovf: 16,
    },
    TimerSpec {
        sixteen: true,
        prescale: prescale_timer01,
        tccrb: 0x81,
        tcnt: 0x84,
        ocra: 0x88,
        ocrb: 0x8a,
        tifr: 0x36,
        timsk: 0x6f,
        compa: 11,
        compb: 12,
        ovf: 13,
    },
    TimerSpec {
        sixteen: false,
        prescale: prescale_timer2,
        tccrb: 0xb1,
        tcnt: 0xb2,
        ocra: 0xb3,
        ocrb: 0xb4,
        tifr: 0x37,
        timsk: 0x70,
        compa: 7,
        compb: 8,
        ovf: 9,
    },
];

const TOV: u8 = 0x01;
const OCFA: u8 = 0x02;
const OCFB: u8 = 0x04;

/// State that is not in the data-space image: the fractional prescaler
/// accumulators.
pub(crate) struct Timers {
    accumulator: [u64; 3],
}

impl Timers {
    pub(crate) fn new() -> Self {
        Self { accumulator: [0; 3] }
    }

    pub(crate) fn reset(&mut self) {
        self.accumulator = [0; 3];
    }
}

impl Cpu {
    /// Advances every running timer by `cycles` CPU cycles.
    pub(crate) fn advance_timers(&mut self, cycles: u64) {
        if cycles == 0 {
            return;
        }
        for (index, spec) in TIMERS.iter().enumerate() {
            let cs = self.data[spec.tccrb as usize] & 0x07;
            let divisor = u64::from((spec.prescale)(cs));
            if divisor == 0 {
                // A stopped timer keeps its fractional accumulator.
                continue;
            }
            let total = self.timers.accumulator[index] + cycles;
            let ticks = total / divisor;
            self.timers.accumulator[index] = total % divisor;
            for _ in 0..ticks {
                self.tick_timer(spec);
            }
        }
    }

    /// Advances the timers across a sleeping core cycle. Idle, standby and
    /// extended standby (modes 0, 6 and 7) keep the timer clock; ADC noise
    /// reduction (1) keeps only the ADC, and power-down/power-save stop it.
    pub(crate) fn advance_sleep(&mut self, cycles: u64) {
        if matches!(self.sleep_mode(), 0 | 6 | 7) {
            self.advance_timers(cycles);
        }
    }

    /// One prescaled tick: compare against the current count, then advance it.
    fn tick_timer(&mut self, spec: &TimerSpec) {
        let maximum = if spec.sixteen { 0xffff } else { 0xff };
        let count = self.timer_reg(&spec.tcnt, spec.sixteen);
        if count == self.timer_reg(&spec.ocra, spec.sixteen) {
            self.raise_flag(spec, OCFA);
        }
        if count == self.timer_reg(&spec.ocrb, spec.sixteen) {
            self.raise_flag(spec, OCFB);
        }
        if count >= maximum {
            self.set_timer_reg(&spec.tcnt, spec.sixteen, 0);
            self.raise_flag(spec, TOV);
        } else {
            self.set_timer_reg(&spec.tcnt, spec.sixteen, count + 1);
        }
    }

    fn timer_reg(&self, addr: &u16, sixteen: bool) -> u16 {
        if sixteen {
            self.data16(*addr)
        } else {
            u16::from(self.data[*addr as usize])
        }
    }

    fn set_timer_reg(&mut self, addr: &u16, sixteen: bool, value: u16) {
        if sixteen {
            self.set_data16(*addr, value);
        } else {
            self.data[*addr as usize] = value as u8;
        }
    }

    fn raise_flag(&mut self, spec: &TimerSpec, mask: u8) {
        self.data[spec.tifr as usize] |= mask;
    }

    /// The highest-priority pending timer interrupt, or `None`. The lowest
    /// vector number wins, as the datasheet orders the vectors.
    pub(crate) fn pending_interrupt(&self) -> Option<u16> {
        let mut pending: Option<u16> = None;
        for spec in &TIMERS {
            let flags = self.data[spec.tifr as usize];
            let enables = self.data[spec.timsk as usize];
            for (mask, vector) in spec.sources() {
                if flags & mask != 0 && enables & mask != 0 {
                    pending = Some(pending.map_or(vector, |current| current.min(vector)));
                }
            }
        }
        pending
    }

    /// Clears the flag behind `vector` when the core enters its handler.
    pub(crate) fn acknowledge_interrupt(&mut self, vector: u16) {
        for spec in &TIMERS {
            for (mask, source) in spec.sources() {
                if source == vector {
                    self.data[spec.tifr as usize] &= !mask;
                    return;
                }
            }
        }
    }

    /// Whether any enabled timer could wake a sleeping core: its clock must
    /// keep running in the selected sleep mode and its mask byte be non-zero.
    pub(crate) fn any_interrupt_enabled(&self) -> bool {
        if !matches!(self.sleep_mode(), 0 | 6 | 7) {
            return false;
        }
        TIMERS.iter().any(|spec| {
            let cs = self.data[spec.tccrb as usize] & 0x07;
            (spec.prescale)(cs) != 0 && self.data[spec.timsk as usize] != 0
        })
    }

    /// Handles a write to a timer flag byte (write-one-to-clear). Every other
    /// timer register stores its byte plainly, as the 16-bit halves preserve
    /// the other byte in the data-space image. Returns false for any other
    /// address, which the caller then stores plainly.
    pub(crate) fn write_timer(&mut self, addr: u16, value: u8) -> bool {
        for spec in &TIMERS {
            if addr == spec.tifr {
                self.data[addr as usize] &= !value;
                return true;
            }
        }
        false
    }
}
