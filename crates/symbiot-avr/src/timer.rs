//! Timer/counters 0, 1 and 2: every waveform generation mode, compare
//! outputs, input capture and external clock inputs.
//!
//! Each timer counts prescaled CPU cycles (or edges on its external clock pin)
//! from `TCNTn`, raises `OCFnA`/`OCFnB` when the count matches a compare
//! register, and raises `TOVn` at the point the datasheet names for its mode:
//! MAX for normal and CTC, TOP for fast PWM, BOTTOM for the phase-correct
//! modes. Compare flags are raised before the count advances, so a zero OCR
//! matches on the first tick, exactly as the hardware does.
//!
//! The waveform mode comes from the datasheet's WGM tables, one table for the
//! 8-bit timers and one for Timer1, stored as data. OCR writes are double
//! buffered at TOP or BOTTOM when the mode says so; a write before the timer
//! starts is active at once. Compare outputs override `PORTx` while their COM
//! bits select a waveform, and FOC strobes change them in non-PWM modes.
//! Timer1 captures `TCNT1` into `ICR1` on the ICP1 edge selected by ICES1, and
//! Timer0/Timer1 can count edges on T0/T1 instead of the CPU clock.

use crate::cpu::{Cpu, Pin, PinState, Port};

/// How a timer's counter moves through one period.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Waveform {
    Normal,
    /// Reserved WGM rows: counts like normal mode, but the compare output
    /// unit does nothing.
    Reserved,
    Ctc,
    FastPwm,
    PhaseCorrect,
    PhaseFrequencyCorrect,
}

/// Where a mode's TOP comes from.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Top {
    /// The timer's full range: `0xff` or `0xffff`.
    Max,
    /// A fixed number of bits, as modes 1-3 and 5-7 of Timer1 select.
    Fixed(u16),
    Ocra,
    Icr,
}

/// When a write to OCRnx reaches the compare unit.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Latch {
    Immediate,
    AtTop,
    AtBottom,
}

/// One row of a WGM table.
#[derive(Clone, Copy)]
struct Wgm {
    waveform: Waveform,
    top: Top,
    latch: Latch,
    /// Whether COM=1 toggles the output in this PWM mode instead of being
    /// reserved. Non-PWM modes always toggle; this flag only matters in PWM.
    toggle: bool,
}

const fn wgm(waveform: Waveform, top: Top, latch: Latch, toggle: bool) -> Wgm {
    Wgm {
        waveform,
        top,
        latch,
        toggle,
    }
}

/// Table 15-5 (8-bit timers). Modes 4 and 6 are reserved: they count like
/// normal mode but the compare output unit stays disconnected.
const WGM8: [Wgm; 8] = [
    wgm(Waveform::Normal, Top::Max, Latch::Immediate, false),
    wgm(Waveform::PhaseCorrect, Top::Max, Latch::AtTop, false),
    wgm(Waveform::Ctc, Top::Ocra, Latch::Immediate, false),
    wgm(Waveform::FastPwm, Top::Max, Latch::AtBottom, false),
    wgm(Waveform::Reserved, Top::Max, Latch::Immediate, false),
    wgm(Waveform::PhaseCorrect, Top::Ocra, Latch::AtTop, true),
    wgm(Waveform::Reserved, Top::Max, Latch::Immediate, false),
    wgm(Waveform::FastPwm, Top::Ocra, Latch::AtBottom, true),
];

/// Table 16-4 (Timer1). Mode 13 is reserved and counts like normal mode.
const WGM16: [Wgm; 16] = [
    wgm(Waveform::Normal, Top::Max, Latch::Immediate, false),
    wgm(Waveform::PhaseCorrect, Top::Fixed(0x00ff), Latch::AtTop, false),
    wgm(Waveform::PhaseCorrect, Top::Fixed(0x01ff), Latch::AtTop, false),
    wgm(Waveform::PhaseCorrect, Top::Fixed(0x03ff), Latch::AtTop, false),
    wgm(Waveform::Ctc, Top::Ocra, Latch::Immediate, false),
    wgm(Waveform::FastPwm, Top::Fixed(0x00ff), Latch::AtBottom, false),
    wgm(Waveform::FastPwm, Top::Fixed(0x01ff), Latch::AtBottom, false),
    wgm(Waveform::FastPwm, Top::Fixed(0x03ff), Latch::AtBottom, false),
    wgm(
        Waveform::PhaseFrequencyCorrect,
        Top::Icr,
        Latch::AtBottom,
        false,
    ),
    wgm(
        Waveform::PhaseFrequencyCorrect,
        Top::Ocra,
        Latch::AtBottom,
        true,
    ),
    wgm(Waveform::PhaseCorrect, Top::Icr, Latch::AtTop, false),
    wgm(Waveform::PhaseCorrect, Top::Ocra, Latch::AtTop, true),
    wgm(Waveform::Ctc, Top::Icr, Latch::Immediate, false),
    wgm(Waveform::Reserved, Top::Max, Latch::Immediate, false),
    wgm(Waveform::FastPwm, Top::Icr, Latch::AtBottom, true),
    wgm(Waveform::FastPwm, Top::Ocra, Latch::AtBottom, true),
];

/// One timer/counter's fixed ATmega328P register map, interrupt vectors,
/// compare-output pins and optional capture and external-clock pins.
struct TimerSpec {
    sixteen: bool,
    prescale: fn(u8) -> u32,
    tccr_a: u16,
    tccr_b: u16,
    /// `TCCRnC`, where the 16-bit timer keeps its FOC strobes.
    tccr_c: Option<u16>,
    tcnt: u16,
    ocra: u16,
    ocrb: u16,
    icr: Option<u16>,
    tifr: u16,
    timsk: u16,
    compa: u16,
    compb: u16,
    ovf: u16,
    capture: Option<Capture>,
    /// The external clock pin of Timer0/Timer1, as `(port, bit)`.
    external: Option<(Port, u8)>,
    outputs: [(Port, u8); 2],
}

/// Timer1's input capture unit: the flag and enable bits and its vector.
struct Capture {
    flag: u8,
    enable: u8,
    vector: u16,
}

impl TimerSpec {
    fn max(&self) -> u16 {
        if self.sixteen {
            0xffff
        } else {
            0x00ff
        }
    }

    fn sources(&self) -> [(u8, u16); 3] {
        [(OCFA, self.compa), (OCFB, self.compb), (TOV, self.ovf)]
    }

    /// The WGM index selected by `TCCRnA[1:0]` and `TCCRnB[4:3]` (or bit 3).
    fn wgm(&self, data: &[u8]) -> Wgm {
        let a = data[self.tccr_a as usize];
        let b = data[self.tccr_b as usize];
        if self.sixteen {
            WGM16[((a & 0x03) | ((b >> 1) & 0x0c)) as usize]
        } else {
            WGM8[((a & 0x03) | ((b >> 1) & 0x04)) as usize]
        }
    }

    /// The active TOP for this mode. OCR and ICR are read from the state and
    /// data image because both can change while the timer runs.
    fn top(&self, data: &[u8], mode: Wgm, active: &[u16; 2]) -> u16 {
        match mode.top {
            Top::Max => self.max(),
            Top::Fixed(value) => value,
            Top::Ocra => active[0],
            Top::Icr => self.icr.map_or(0, |addr| data16(data, addr)),
        }
    }

    /// The bits of OCRnx and TCNT that participate in a compare. Modes with a
    /// fixed TOP narrower than the timer ignore the unused high bits.
    fn compare_mask(&self, mode: Wgm) -> u16 {
        match mode.top {
            Top::Fixed(value) => value,
            _ => self.max(),
        }
    }

    fn com(&self, data: &[u8], channel: usize) -> u8 {
        let shift = 6 - 2 * channel as u8;
        (data[self.tccr_a as usize] >> shift) & 0x03
    }

    fn ocr_addr(&self, channel: usize) -> u16 {
        if channel == 0 {
            self.ocra
        } else {
            self.ocrb
        }
    }

    /// Whether `addr` is a register write this timer owns.
    fn owns(&self, addr: u16) -> bool {
        let two_byte = |base: u16| addr == base || (self.sixteen && addr == base + 1);
        addr == self.tccr_a
            || addr == self.tccr_b
            || Some(addr) == self.tccr_c
            || two_byte(self.tcnt)
            || two_byte(self.ocra)
            || two_byte(self.ocrb)
            || self.icr.is_some_and(two_byte)
    }
}

/// Timer0 and Timer1 share the ATmega328P prescaler table; `6` and `7` select
/// external clock pins, which are ticked from `timer_pin_edge`, not from CPU
/// cycles.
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
        tccr_a: 0x44,
        tccr_b: 0x45,
        tccr_c: None,
        tcnt: 0x46,
        ocra: 0x47,
        ocrb: 0x48,
        icr: None,
        tifr: 0x35,
        timsk: 0x6e,
        compa: 14,
        compb: 15,
        ovf: 16,
        capture: None,
        external: Some((Port::D, 4)),
        outputs: [(Port::D, 6), (Port::D, 5)],
    },
    TimerSpec {
        sixteen: true,
        prescale: prescale_timer01,
        tccr_a: 0x80,
        tccr_b: 0x81,
        tccr_c: Some(0x82),
        tcnt: 0x84,
        ocra: 0x88,
        ocrb: 0x8a,
        icr: Some(0x86),
        tifr: 0x36,
        timsk: 0x6f,
        compa: 11,
        compb: 12,
        ovf: 13,
        capture: Some(Capture {
            flag: ICF,
            enable: ICIE,
            vector: 10,
        }),
        external: Some((Port::D, 5)),
        outputs: [(Port::B, 1), (Port::B, 2)],
    },
    TimerSpec {
        sixteen: false,
        prescale: prescale_timer2,
        tccr_a: 0xb0,
        tccr_b: 0xb1,
        tccr_c: None,
        tcnt: 0xb2,
        ocra: 0xb3,
        ocrb: 0xb4,
        icr: None,
        tifr: 0x37,
        timsk: 0x70,
        compa: 7,
        compb: 8,
        ovf: 9,
        capture: None,
        external: None,
        outputs: [(Port::B, 3), (Port::D, 3)],
    },
];

const TOV: u8 = 0x01;
const OCFA: u8 = 0x02;
const OCFB: u8 = 0x04;
const ICF: u8 = 0x20;
const ICIE: u8 = 0x20;

/// One compare channel's waveform latch: the level it drives and whether it
/// currently overrides the port.
#[derive(Clone, Copy)]
struct Channel {
    level: bool,
    connected: bool,
}

impl Channel {
    fn new() -> Self {
        Self {
            level: false,
            connected: false,
        }
    }
}

/// State that is not in the data-space image: the fractional prescaler
/// accumulator, the counting direction, the active and buffered OCR values,
/// and the compare output latches.
#[derive(Clone, Copy)]
struct TimerState {
    accumulator: u64,
    started: bool,
    up: bool,
    active_ocr: [u16; 2],
    next_ocr: [u16; 2],
    channels: [Channel; 2],
}

impl TimerState {
    fn new() -> Self {
        Self {
            accumulator: 0,
            started: false,
            up: true,
            active_ocr: [0; 2],
            next_ocr: [0; 2],
            channels: [Channel::new(); 2],
        }
    }
}

/// The three timers' non-register state.
pub(crate) struct Timers {
    state: [TimerState; 3],
}

impl Timers {
    pub(crate) fn new() -> Self {
        Self {
            state: [TimerState::new(); 3],
        }
    }

    pub(crate) fn reset(&mut self) {
        self.state = [TimerState::new(); 3];
    }
}

fn data16(data: &[u8], addr: u16) -> u16 {
    let low = data.get(addr as usize).copied().unwrap_or(0);
    let high = data.get(addr as usize + 1).copied().unwrap_or(0);
    u16::from_le_bytes([low, high])
}

impl Cpu {
    /// Advances every running timer by `cycles` CPU cycles.
    pub(crate) fn advance_timers(&mut self, cycles: u64) {
        if cycles == 0 {
            return;
        }
        for (index, spec) in TIMERS.iter().enumerate() {
            let cs = self.data[spec.tccr_b as usize] & 0x07;
            let divisor = u64::from((spec.prescale)(cs));
            if divisor == 0 {
                // A stopped timer keeps its fractional accumulator; an
                // external-clock timer is ticked by its pin instead.
                continue;
            }
            let total = self.timers.state[index].accumulator + cycles;
            let ticks = total / divisor;
            self.timers.state[index].accumulator = total % divisor;
            let mut state = self.timers.state[index];
            for _ in 0..ticks {
                self.tick_timer(spec, &mut state);
            }
            self.timers.state[index] = state;
        }
    }

    /// Advances the timers across a sleeping core cycle. Idle, standby and
    /// extended standby (modes 0, 6 and 7) keep the timer clock; ADC noise
    /// reduction (1) keeps only the ADC, and power-down/power-save stop it.
    pub(crate) fn advance_sleep(&mut self, cycles: u64) {
        if matches!(self.sleep_mode(), 0 | 6 | 7) {
            self.advance_timers(cycles);
        }
        // Idle and ADC noise reduction keep the ADC clock. Every other mode
        // stops it, so an in-flight conversion waits out the paused cycles.
        if matches!(self.sleep_mode(), 0 | 1) {
            self.advance_adc_to(self.cycles);
        } else {
            self.pause_adc(cycles);
        }
        // Only idle mode keeps the I/O clock the USART runs on. Other modes
        // stop its clock, so in-flight frame deadlines pause for those cycles.
        if self.sleep_mode() == 0 {
            self.advance_usart_to(self.cycles);
        } else {
            self.pause_usart(cycles);
        }
        // The SPI clock is the CPU clock divided; only idle mode keeps it.
        if self.sleep_mode() == 0 {
            self.advance_spi_to(self.cycles);
        } else {
            self.pause_spi(cycles);
        }
        // TWI's SCL is derived from the same I/O clock, so idle mode alone
        // lets a bus action finish; other modes pause its deadline.
        if self.sleep_mode() == 0 {
            self.advance_twi_to(self.cycles);
        } else {
            self.pause_twi(cycles);
        }
        // The EEPROM has its own clock and keeps writing in every sleep mode.
        self.advance_eeprom_to(self.cycles);
        // The watchdog runs from its own 128 kHz oscillator in every mode.
        self.advance_watchdog_to(self.cycles);
    }

    /// One prescaled tick: compare against the current count, advance it, then
    /// apply the boundary events the mode defines.
    fn tick_timer(&mut self, spec: &TimerSpec, state: &mut TimerState) {
        let mode = spec.wgm(&self.data);
        let mask = spec.compare_mask(mode);
        if !state.started {
            // Configuration written while the timer was stopped is active at
            // once, not at the first TOP or BOTTOM.
            state.active_ocr = [
                self.timer_reg(&spec.ocr_addr(0), spec.sixteen) & mask,
                self.timer_reg(&spec.ocr_addr(1), spec.sixteen) & mask,
            ];
            state.next_ocr = state.active_ocr;
            state.started = true;
        }
        self.sync_outputs(spec, state, false);
        let top = spec.top(&self.data, mode, &state.active_ocr);
        let count = self.timer_reg(&spec.tcnt, spec.sixteen);
        let phase = matches!(
            mode.waveform,
            Waveform::PhaseCorrect | Waveform::PhaseFrequencyCorrect
        );
        if !(phase && top == 0 && count == 0) {
            self.compare_tick(spec, state, mode, count, top, mask);
        }
        let boundary = self.advance_count(spec, state, mode, count, top);
        self.boundary_tick(spec, state, mode, boundary);
    }

    /// Raises each channel's compare flag and moves its output latch at a
    /// compare match. The match is tested against the count before it advances.
    fn compare_tick(
        &mut self,
        spec: &TimerSpec,
        state: &mut TimerState,
        mode: Wgm,
        count: u16,
        top: u16,
        mask: u16,
    ) {
        for channel in 0..2 {
            let ocr = state.active_ocr[channel] & mask;
            if count != ocr {
                continue;
            }
            self.raise_flag(spec, if channel == 0 { OCFA } else { OCFB });
            if matches!(mode.waveform, Waveform::Reserved) {
                continue;
            }
            let com = spec.com(&self.data, channel);
            let slot = &mut state.channels[channel];
            if !slot.connected || com == 0 {
                continue;
            }
            // Toggle-on-compare in PWM modes exists only on channel A.
            let toggle = mode.toggle && channel == 0;
            let level = match mode.waveform {
                Waveform::Reserved => continue,
                Waveform::Normal | Waveform::Ctc => match com {
                    1 => !slot.level,
                    2 => false,
                    _ => true,
                },
                Waveform::FastPwm => match com {
                    1 if toggle => !slot.level,
                    1 => continue,
                    2 if ocr >= top => continue,
                    2 => false,
                    3 if ocr >= top => continue,
                    _ => true,
                },
                Waveform::PhaseCorrect | Waveform::PhaseFrequencyCorrect => match com {
                    1 if toggle => !slot.level,
                    1 => continue,
                    2 if ocr == 0 => false,
                    2 if ocr >= top => true,
                    3 if ocr == 0 => true,
                    3 if ocr >= top => false,
                    2 => !state.up,
                    _ => state.up,
                },
            };
            slot.level = level;
            self.apply_override(spec.outputs[channel], Some(level));
        }
    }

    /// Moves the counter one tick and reports the boundary it reached.
    fn advance_count(
        &mut self,
        spec: &TimerSpec,
        state: &mut TimerState,
        mode: Wgm,
        count: u16,
        top: u16,
    ) -> Option<Boundary> {
        let (next, boundary) = match mode.waveform {
            Waveform::Normal | Waveform::Reserved => {
                if count >= spec.max() {
                    (0, Some(Boundary::Max))
                } else {
                    (count + 1, None)
                }
            }
            Waveform::Ctc => {
                if count >= top {
                    if top == spec.max() {
                        (0, Some(Boundary::Max))
                    } else {
                        (0, Some(Boundary::Top))
                    }
                } else {
                    (count + 1, None)
                }
            }
            Waveform::FastPwm => {
                if count >= top {
                    (0, Some(Boundary::Top))
                } else {
                    (count + 1, None)
                }
            }
            Waveform::PhaseCorrect | Waveform::PhaseFrequencyCorrect => {
                if top == 0 && count == 0 {
                    // TOP=0 holds the counter at BOTTOM; the Top boundary
                    // still carries the AtTop latch.
                    (0, Some(Boundary::Top))
                } else if !state.up && count == 0 {
                    state.up = true;
                    (1, Some(Boundary::Bottom))
                } else if state.up {
                    if count > top {
                        // A value written above TOP keeps counting up until it
                        // wraps, as the hardware comparator does.
                        if count >= spec.max() {
                            (0, None)
                        } else {
                            (count + 1, None)
                        }
                    } else if count == top {
                        state.up = false;
                        (top - 1, Some(Boundary::Top))
                    } else {
                        (count + 1, None)
                    }
                } else {
                    (count - 1, None)
                }
            }
        };
        self.set_timer_reg(&spec.tcnt, spec.sixteen, next);
        boundary
    }

    /// Applies the flag and output actions that belong to a boundary.
    fn boundary_tick(
        &mut self,
        spec: &TimerSpec,
        state: &mut TimerState,
        mode: Wgm,
        boundary: Option<Boundary>,
    ) {
        match boundary {
            Some(Boundary::Max) => self.raise_flag(spec, TOV),
            Some(Boundary::Top) => match mode.waveform {
                Waveform::FastPwm => {
                    self.bottom_outputs(spec, state);
                    self.raise_flag(spec, TOV);
                    if mode.latch == Latch::AtBottom {
                        state.active_ocr = state.next_ocr;
                    }
                }
                Waveform::PhaseCorrect | Waveform::PhaseFrequencyCorrect
                    if mode.latch == Latch::AtTop =>
                {
                    // The compare at TOP still used the old OCR; the new value
                    // takes over once the counter leaves TOP.
                    state.active_ocr = state.next_ocr;
                }
                _ => {}
            },
            Some(Boundary::Bottom) => {
                self.raise_flag(spec, TOV);
                if mode.latch == Latch::AtBottom {
                    state.active_ocr = state.next_ocr;
                }
            }
            None => {}
        }
    }

    /// Fast PWM's BOTTOM event: non-inverting channels set, inverting clear.
    fn bottom_outputs(&mut self, spec: &TimerSpec, state: &mut TimerState) {
        for channel in 0..2 {
            let level = match spec.com(&self.data, channel) {
                2 => true,
                3 => false,
                _ => continue,
            };
            let slot = &mut state.channels[channel];
            if !slot.connected {
                continue;
            }
            slot.level = level;
            self.apply_override(spec.outputs[channel], Some(level));
        }
    }

    /// Connects or releases each compare output and applies its current level.
    /// A channel that has just been connected starts from the level the
    /// waveform generator would already hold, so enabling PWM mid-period does
    /// not emit a false edge. On a timer control write, a fixed-level output
    /// re-aims at the new wave while a toggle output keeps its latch.
    fn sync_outputs(&mut self, spec: &TimerSpec, state: &mut TimerState, refresh: bool) {
        let mode = spec.wgm(&self.data);
        let mask = spec.compare_mask(mode);
        let ocr = [
            self.ocr_now(spec, state, 0, mask),
            self.ocr_now(spec, state, 1, mask),
        ];
        let top = spec.top(&self.data, mode, &ocr);
        let count = self.timer_reg(&spec.tcnt, spec.sixteen);
        for (channel, ocr) in ocr.iter().copied().enumerate() {
            let com = spec.com(&self.data, channel);
            let toggle = mode.toggle && channel == 0;
            let allowed = com != 0
                && match mode.waveform {
                    Waveform::Reserved => false,
                    Waveform::Normal | Waveform::Ctc => true,
                    _ => com != 1 || toggle,
                };
            if allowed && !state.channels[channel].connected {
                let level = self.initial_level(spec, mode, channel, count, top, ocr, state.up);
                state.channels[channel] = Channel {
                    level,
                    connected: true,
                };
            } else if !allowed {
                state.channels[channel].connected = false;
            } else if refresh && com != 1 && !matches!(mode.waveform, Waveform::Normal | Waveform::Ctc) {
                state.channels[channel].level =
                    self.initial_level(spec, mode, channel, count, top, ocr, state.up);
            }
            let desired = if state.channels[channel].connected {
                Some(state.channels[channel].level)
            } else {
                None
            };
            self.apply_override(spec.outputs[channel], desired);
        }
    }

    /// The OCR value the compare unit is using: before the timer has run for
    /// the first time, a register write made while stopped is already active.
    fn ocr_now(&self, spec: &TimerSpec, state: &TimerState, channel: usize, mask: u16) -> u16 {
        if state.started {
            state.active_ocr[channel] & mask
        } else {
            self.timer_reg(&spec.ocr_addr(channel), spec.sixteen) & mask
        }
    }

    /// The level a newly connected channel drives: the port's own bit in
    /// non-PWM and toggle modes, and the waveform's level at the current count
    /// for the fixed-level PWM outputs.
    #[allow(clippy::too_many_arguments)]
    fn initial_level(
        &self,
        spec: &TimerSpec,
        mode: Wgm,
        channel: usize,
        count: u16,
        top: u16,
        ocr: u16,
        up: bool,
    ) -> bool {
        let com = spec.com(&self.data, channel);
        let (port, bit) = spec.outputs[channel];
        let port = self.port_output(port, bit);
        match mode.waveform {
            Waveform::Normal | Waveform::Ctc | Waveform::Reserved => port,
            Waveform::FastPwm => match com {
                2 => count <= ocr,
                3 => count > ocr,
                _ => port,
            },
            Waveform::PhaseCorrect | Waveform::PhaseFrequencyCorrect => match com {
                2 if ocr == 0 => false,
                2 if ocr >= top => true,
                3 if ocr == 0 => true,
                3 if ocr >= top => false,
                2 if up => count <= ocr,
                2 => count < ocr,
                3 if up => count > ocr,
                _ => count >= ocr,
            },
        }
    }

    /// Sets or clears one bit of the timer override layer on a port, emitting
    /// a pin event only when the effective state changes.
    fn apply_override(&mut self, output: (Port, u8), desired: Option<bool>) {
        let (port, bit) = output;
        let index = port.index();
        let mask = 1u8 << bit;
        let state = &mut self.ports[index];
        let before_mask = state.override_mask & mask;
        let before_value = state.override_value & mask;
        match desired {
            Some(true) => {
                state.override_mask |= mask;
                state.override_value |= mask;
            }
            Some(false) => {
                state.override_mask |= mask;
                state.override_value &= !mask;
            }
            None => {
                state.override_mask &= !mask;
                state.override_value &= !mask;
            }
        }
        let after_mask = state.override_mask & mask;
        let after_value = state.override_value & mask;
        if before_mask != after_mask || (after_mask != 0 && before_value != after_value) {
            self.refresh_port(index);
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

    /// The highest-priority pending interrupt, or `None`. The lowest vector
    /// number wins, as the datasheet orders the vectors.
    pub(crate) fn pending_interrupt(&self) -> Option<u16> {
        let mut pending: Option<u16> = self.usart_pending_interrupt();
        if let Some(vector) = self.adc_pending_interrupt() {
            pending = Some(pending.map_or(vector, |current| current.min(vector)));
        }
        if let Some(vector) = self.spi_pending_interrupt() {
            pending = Some(pending.map_or(vector, |current| current.min(vector)));
        }
        if let Some(vector) = self.twi_pending_interrupt() {
            pending = Some(pending.map_or(vector, |current| current.min(vector)));
        }
        if let Some(vector) = self.eeprom_pending_interrupt() {
            pending = Some(pending.map_or(vector, |current| current.min(vector)));
        }
        if let Some(vector) = self.watchdog_pending_interrupt() {
            pending = Some(pending.map_or(vector, |current| current.min(vector)));
        }
        for spec in &TIMERS {
            let flags = self.data[spec.tifr as usize];
            let enables = self.data[spec.timsk as usize];
            for (mask, vector) in spec.sources() {
                if flags & mask != 0 && enables & mask != 0 {
                    pending = Some(pending.map_or(vector, |current| current.min(vector)));
                }
            }
            if let Some(capture) = &spec.capture {
                if flags & capture.flag != 0 && enables & capture.enable != 0 {
                    pending = Some(pending.map_or(capture.vector, |current| {
                        current.min(capture.vector)
                    }));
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
            if let Some(capture) = &spec.capture {
                if capture.vector == vector {
                    self.data[spec.tifr as usize] &= !capture.flag;
                    return;
                }
            }
        }
        self.usart_acknowledge_interrupt(vector);
        self.adc_acknowledge_interrupt(vector);
        self.spi_acknowledge_interrupt(vector);
        self.twi_acknowledge_interrupt(vector);
        self.eeprom_acknowledge_interrupt(vector);
        self.watchdog_acknowledge_interrupt(vector);
    }

    /// Whether any enabled source could wake a sleeping core: a timer needs
    /// its clock kept running by the sleep mode, and the USART only runs in
    /// idle mode.
    pub(crate) fn any_interrupt_enabled(&self) -> bool {
        let timer_can_wake = matches!(self.sleep_mode(), 0 | 6 | 7)
            && TIMERS.iter().any(|spec| {
                let cs = self.data[spec.tccr_b as usize] & 0x07;
                let clocked = (spec.prescale)(cs) != 0 || (spec.external.is_some() && cs >= 6);
                clocked && self.data[spec.timsk as usize] != 0
            });
        timer_can_wake
            || self.usart_can_wake()
            || self.adc_can_wake()
            || self.spi_can_wake()
            || self.twi_can_wake()
            || self.eeprom_can_wake()
            || self.watchdog_can_wake()
    }

    /// Stores a timer register write. Flag bytes clear on a one; FOC bits are
    /// strobes; every other timer register stores and re-syncs the outputs.
    /// Returns false for any other address, which the caller stores plainly.
    pub(crate) fn write_timer(&mut self, addr: u16, value: u8) -> bool {
        for (index, spec) in TIMERS.iter().enumerate() {
            if addr == spec.tifr {
                self.data[addr as usize] &= !value;
                return true;
            }
            if Some(addr) == spec.tccr_c {
                self.force_compare(spec, index, value);
                return true;
            }
            if addr == spec.tccr_b {
                if !spec.sixteen {
                    self.force_compare(spec, index, value);
                }
                self.data[addr as usize] = if spec.sixteen { value } else { value & 0x3f };
                let mut state = self.timers.state[index];
                self.sync_outputs(spec, &mut state, true);
                self.timers.state[index] = state;
                return true;
            }
            if addr == spec.tccr_a {
                self.data[addr as usize] = value;
                let mut state = self.timers.state[index];
                self.sync_outputs(spec, &mut state, true);
                self.timers.state[index] = state;
                return true;
            }
            if spec.owns(addr) {
                self.data[addr as usize] = value;
                self.note_register_write(spec, index, addr);
                return true;
            }
        }
        false
    }

    /// Updates the state that mirrors a timer register write: the direction
    /// and buffered OCR values for TCNT and OCR writes.
    fn note_register_write(&mut self, spec: &TimerSpec, index: usize, addr: u16) {
        let mut state = self.timers.state[index];
        if addr == spec.tcnt {
            state.up = true;
            self.timers.state[index] = state;
            return;
        }
        for channel in 0..2 {
            let ocr = spec.ocr_addr(channel);
            if addr != ocr && !(spec.sixteen && addr == ocr + 1) {
                continue;
            }
            let mode = spec.wgm(&self.data);
            let value = self.timer_reg(&ocr, spec.sixteen) & spec.compare_mask(mode);
            self.set_timer_reg(&ocr, spec.sixteen, value);
            state.next_ocr[channel] = value;
            if mode.latch == Latch::Immediate || !state.started {
                state.active_ocr[channel] = value;
            }
            self.timers.state[index] = state;
            return;
        }
    }

    /// Applies a FOC strobe. FOC only acts in non-PWM modes and never raises a
    /// compare flag.
    fn force_compare(&mut self, spec: &TimerSpec, index: usize, value: u8) {
        let mode = spec.wgm(&self.data);
        if !matches!(mode.waveform, Waveform::Normal | Waveform::Ctc) {
            return;
        }
        let mut state = self.timers.state[index];
        for channel in 0..2 {
            let bit = 0x80 >> channel;
            if value & bit == 0 {
                continue;
            }
            let com = spec.com(&self.data, channel);
            if com == 0 {
                continue;
            }
            let slot = &mut state.channels[channel];
            if !slot.connected {
                let (port, bit) = spec.outputs[channel];
                slot.level = self.port_output(port, bit);
                slot.connected = true;
            }
            let level = match com {
                1 => !slot.level,
                2 => false,
                _ => true,
            };
            slot.level = level;
            self.apply_override(spec.outputs[channel], Some(level));
        }
        self.timers.state[index] = state;
    }

    /// One edge on a pin that a timer watches: the external clock of Timer0 or
    /// Timer1, or Timer1's input capture.
    pub(crate) fn timer_pin_edge(&mut self, pin: Pin, high: bool) {
        if !matches!(self.pin_state(pin), PinState::Input | PinState::InputPullUp) {
            return;
        }
        for (index, spec) in TIMERS.iter().enumerate() {
            let Some((port, bit)) = spec.external else {
                continue;
            };
            if pin != Pin::new(port, bit) {
                continue;
            }
            let cs = self.data[spec.tccr_b as usize] & 0x07;
            let tick = matches!((cs, high), (6, false) | (7, true));
            if tick {
                let mut state = self.timers.state[index];
                self.tick_timer(spec, &mut state);
                self.timers.state[index] = state;
                self.flush_pending();
            }
        }
        if pin == Pin::new(Port::B, 0) {
            self.capture_input(high);
        }
    }

    /// Timer1's input capture: copy TCNT1 into ICR1 on the edge ICES1 selects,
    /// unless ICR1 is the mode's TOP. The four-cycle noise canceller is not
    /// modelled.
    fn capture_input(&mut self, high: bool) {
        let spec = &TIMERS[1];
        let Some(capture) = &spec.capture else {
            return;
        };
        let mode = spec.wgm(&self.data);
        if mode.top == Top::Icr {
            return;
        }
        let rising = self.data[spec.tccr_b as usize] & 0x40 != 0;
        if high != rising {
            return;
        }
        let count = self.timer_reg(&spec.tcnt, spec.sixteen);
        if let Some(icr) = spec.icr {
            self.set_timer_reg(&icr, true, count);
        }
        self.data[spec.tifr as usize] |= capture.flag;
    }
}

/// The boundary one tick reached, which decides flags and output actions.
#[derive(Clone, Copy)]
enum Boundary {
    /// The timer's full range: normal mode and CTC with TOP=MAX.
    Max,
    /// A mode's TOP: fast PWM wraps and updates here; phase-correct latches
    /// OCR here after the compare at TOP.
    Top,
    /// The bottom of a phase-correct period.
    Bottom,
}
