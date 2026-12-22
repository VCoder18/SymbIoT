//! The ATmega328P watchdog timer: `WDTCSR` control and status, `MCUSR`'s
//! watchdog-reset flag, the timed change sequence, the watchdog oscillator's
//! timeout periods and the watchdog interrupt.
//!
//! `WDTCSR` writes follow the reference register protocol: writing `WDCE` with
//! `WDE` opens a four-cycle change window and is otherwise a no-op on the
//! stored bits, while a write outside that window preserves the protected
//! `WDE`/`WDP` bits. `WDIF` is write-one-to-clear and reads back composed from
//! the latched flag. The timer runs from its own 128 kHz oscillator, which is
//! 125 CPU cycles per watchdog cycle at 16 MHz, and keeps counting in every
//! sleep mode. A timeout raises `WDIF` (and the interrupt, vector 6) when
//! `WDIE` is set; in combined `WDE`+`WDIE` mode the first timeout interrupts
//! and clears `WDIE`, and the next timeout resets the CPU and sets
//! `MCUSR.WDRF`. A `WDE`-only timeout resets immediately. `WDR` restarts the
//! timeout while the watchdog is enabled, and resets the core's peripheral
//! and register state like any other reset while leaving SRAM and data memory
//! alone.

use crate::cpu::Cpu;

pub(crate) const MCUSR: u16 = 0x54;
pub(crate) const WDTCSR: u16 = 0x60;

const WDIF: u8 = 0x80;
const WDIE: u8 = 0x40;
const WDP3: u8 = 0x20;
const WDCE: u8 = 0x10;
const WDE: u8 = 0x08;
const WDP2: u8 = 0x04;
const WDP1: u8 = 0x02;
const WDP0: u8 = 0x01;

const STORED: u8 = WDIE | WDP3 | WDE | WDP2 | WDP1 | WDP0;
const PROTECTED: u8 = WDE | WDP3 | WDP2 | WDP1 | WDP0;
const WDRF: u8 = 0x08;

const VECTOR: u16 = 6;
const WINDOW_CYCLES: u64 = 4;
/// 16 MHz CPU clock divided by the watchdog's 128 kHz oscillator.
const CYCLES_PER_WATCHDOG_CYCLE: u64 = 125;
const MINIMUM_WATCHDOG_CYCLES: u64 = 2048;

pub(crate) struct Watchdog {
    control: u8,
    flag: bool,
    interrupt_latched: bool,
    change_until: u64,
    deadline: u64,
}

impl Watchdog {
    pub(crate) fn new() -> Self {
        Self {
            control: 0,
            flag: false,
            interrupt_latched: false,
            change_until: 0,
            deadline: 0,
        }
    }

    /// Restores the register defaults, dropping any change window,
    /// armed timeout and pending flag; `MCUSR` is left to the CPU data space.
    pub(crate) fn reset(&mut self, data: &mut [u8]) {
        *self = Self::new();
        self.refresh(data);
    }

    fn enabled(&self) -> bool {
        self.control & (WDE | WDIE) != 0
    }

    fn timeout_cycles(&self) -> u64 {
        let code = ((self.control & WDP3) >> 2) | (self.control & (WDP2 | WDP1 | WDP0));
        (MINIMUM_WATCHDOG_CYCLES << u32::from(code)) * CYCLES_PER_WATCHDOG_CYCLE
    }

    fn restart(&mut self, now: u64) {
        self.deadline = now.saturating_add(self.timeout_cycles());
    }

    fn refresh(&self, data: &mut [u8]) {
        if let Some(slot) = data.get_mut(WDTCSR as usize) {
            *slot = (self.control & STORED) | if self.flag { WDIF } else { 0 };
        }
    }

    /// Handles one `WDTCSR` write. The arming write (`WDCE`|`WDE`) only opens the four-cycle change window;
    /// every other write stores `WDIE` and, inside the window, the protected prescaler and `WDE` bits.
    /// Any write while the watchdog is enabled restarts the timeout.
    pub(crate) fn write_control(&mut self, value: u8, now: u64, data: &mut [u8]) {
        if value & WDCE != 0 && value & WDE != 0 {
            self.change_until = now.saturating_add(WINDOW_CYCLES);
        } else {
            let mut stored = value & STORED;
            if now >= self.change_until {
                stored = (stored & !PROTECTED) | (self.control & PROTECTED);
            }
            self.control = stored;
            if self.control & WDIE == 0 {
                self.interrupt_latched = false;
            }
        }
        if value & WDIF != 0 {
            self.flag = false;
            self.interrupt_latched = false;
        }
        if self.enabled() {
            self.restart(now);
        }
        self.refresh(data);
    }

    /// Services the watchdog (`WDR`): only an enabled watchdog has a running timeout to restart.
    pub(crate) fn service(&mut self, now: u64) {
        if self.enabled() {
            self.restart(now);
        }
    }

    /// Advances to absolute cycle `now` and reports whether the timeout asks for a system reset.
    /// In combined `WDE`+`WDIE` mode, the first timeout latches the interrupt and clears `WDIE`; the next timeout returns true.
    pub(crate) fn advance(&mut self, now: u64, data: &mut [u8]) -> bool {
        if !self.enabled() || now < self.deadline {
            return false;
        }
        while now >= self.deadline {
            let wde = self.control & WDE != 0;
            let wdie = self.control & WDIE != 0;
            if wdie {
                self.flag = true;
                self.interrupt_latched = true;
                if wde {
                    self.control &= !WDIE;
                }
            } else if wde {
                return true;
            }
            let timeout = self.timeout_cycles();
            self.deadline = self.deadline.saturating_add(timeout);
        }
        self.refresh(data);
        false
    }

    pub(crate) fn pending_interrupt(&self) -> Option<u16> {
        let latched = self.flag && (self.control & WDIE != 0 || self.interrupt_latched);
        latched.then_some(VECTOR)
    }

    pub(crate) fn acknowledge(&mut self, data: &mut [u8]) {
        self.flag = false;
        self.interrupt_latched = false;
        self.refresh(data);
    }

    /// An enabled watchdog can end a sleep in every mode, through its
    /// interrupt or through the reset it requests.
    pub(crate) fn can_wake(&self) -> bool {
        self.enabled()
    }
}

impl Cpu {
    pub(crate) fn write_watchdog(&mut self, addr: u16, value: u8) -> bool {
        if addr != WDTCSR {
            return false;
        }
        let now = self.cycles;
        self.watchdog.write_control(value, now, &mut self.data);
        true
    }

    pub(crate) fn service_watchdog(&mut self, now: u64) {
        self.watchdog.service(now);
    }

    pub(crate) fn advance_watchdog_to(&mut self, now: u64) {
        if self.watchdog.advance(now, &mut self.data) {
            self.reset();
            if let Some(slot) = self.data.get_mut(MCUSR as usize) {
                *slot |= WDRF;
            }
            self.wdr = true;
        }
    }

    pub(crate) fn watchdog_pending_interrupt(&self) -> Option<u16> {
        self.watchdog.pending_interrupt()
    }

    pub(crate) fn watchdog_acknowledge_interrupt(&mut self, vector: u16) {
        if vector == VECTOR {
            self.watchdog.acknowledge(&mut self.data);
        }
    }

    pub(crate) fn watchdog_can_wake(&self) -> bool {
        self.watchdog.can_wake()
    }
}