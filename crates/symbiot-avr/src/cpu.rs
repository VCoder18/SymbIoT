use std::fmt;

use crate::adc::Adc;
use crate::gpio::PortState;
use crate::eeprom::Eeprom;
use crate::hex::{self, HexError};
use crate::spi::Spi;
use crate::timer::Timers;
use crate::twi::Twi;
use crate::usart::{Usart, UDR0};
use crate::watchdog::Watchdog;

pub(crate) const SP: usize = 93;
pub(crate) const SREG: usize = 95;
pub(crate) const RAMPZ: usize = 0x5b;
pub(crate) const EIND: usize = 0x5c;
const SMCR: usize = 0x53;

/// The three GPIO ports an ATmega328P has.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Port {
    B,
    C,
    D,
}

impl Port {
    pub(crate) fn index(self) -> usize {
        match self {
            Port::B => 0,
            Port::C => 1,
            Port::D => 2,
        }
    }
}

/// One pin: a port and a bit within it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Pin {
    pub port: Port,
    pub bit: u8,
}

impl Pin {
    pub fn new(port: Port, bit: u8) -> Self {
        assert!(bit < 8, "pin bit out of range");
        Self { port, bit }
    }
}

/// What a pin is doing, as the digital side sees it.
///
/// `Low` and `High` are driven outputs; `Input` is high-impedance;
/// `InputPullUp` is high-impedance with the internal pull-up enabled.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PinState {
    Low,
    High,
    Input,
    InputPullUp,
}

/// A pin state change, stamped with the cycle count when it took effect.
///
/// `at` is the value of [`Cpu::cycles`] after the instruction that changed the
/// pin finished. A one-cycle instruction that starts at cycle 0 lands at `at = 1`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PinEvent {
    pub pin: Pin,
    pub state: PinState,
    pub at: u64,
}

/// One call to [`Cpu::run_cycles`]: the cycles actually consumed and the pin
/// changes produced on the way.
///
/// Instructions are atomic, so `cycles` can exceed the budget by the length of
/// the last instruction minus one. The caller asks for a boundary; the core
/// reports the boundary it actually reached.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct PinEvents {
    pub cycles: u64,
    pub events: Vec<PinEvent>,
}

/// Why a core refused an Intel HEX load.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum LoadError {
    /// The Intel HEX text was malformed.
    Hex(HexError),
    /// The image extends past the end of this core's flash.
    NotInFlash,
}

impl From<HexError> for LoadError {
    fn from(error: HexError) -> Self {
        LoadError::Hex(error)
    }
}

impl fmt::Display for LoadError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            LoadError::Hex(error) => error.fmt(f),
            LoadError::NotInFlash => write!(f, "image does not fit in flash"),
        }
    }
}

impl std::error::Error for LoadError {}

/// An ATmega328P core: flash, data space, program counter, cycle counter and
/// the three GPIO ports.
///
/// `data` is the data-space image (32 registers, 64 I/O bytes, SRAM); `flash`
/// is the program, one instruction word per entry. `pc` is a word index into
/// `flash`.
pub struct Cpu {
    pub data: Vec<u8>,
    pub flash: Vec<u16>,
    pub pc: u32,
    pub cycles: u64,
    pub(crate) pc22: bool,
    pub(crate) ports: [PortState; 3],
    pub(crate) pending: Vec<(Pin, PinState)>,
    pub(crate) events: Vec<PinEvent>,
    pub(crate) wdr: bool,
    pub(crate) timers: Timers,
    pub(crate) usart: Usart,
    pub(crate) adc: Adc,
    pub(crate) spi: Spi,
    pub(crate) twi: Twi,
    pub(crate) eeprom: Eeprom,
    pub(crate) watchdog: Watchdog,
    pub(crate) sleeping: bool,
    pub(crate) interrupt_delay: bool,
}

impl Cpu {
    /// A 32 KiB ATmega328P: 16K words of flash and 2 KiB of SRAM.
    ///
    /// `program` is copied into the start of flash; the rest is `NOP` (zero).
    pub fn new(program: Vec<u16>) -> Self {
        assert!(
            program.len() <= 0x4000,
            "ATmega328P flash is 32 KiB (0x4000 words)"
        );
        let mut flash = program;
        flash.resize(0x4000, 0);
        Self::with_memory(flash, 0x800)
    }

    /// A core with an explicit flash length and SRAM size: `sram_bytes` after
    /// the 0x100 bytes of registers and I/O. Used by the oracle and for parts
    /// with more flash than an ATmega328P.
    pub fn with_memory(flash: Vec<u16>, sram_bytes: usize) -> Self {
        assert!(!flash.is_empty(), "flash must not be empty");
        assert!(sram_bytes <= 0xfe00, "data space exceeds 16 bits");
        let data = vec![0u8; sram_bytes + 0x100];
        let pc22 = flash.len() > 0x10000;
        let mut cpu = Self {
            data,
            flash,
            pc: 0,
            cycles: 0,
            pc22,
            ports: [PortState::new(); 3],
            pending: Vec::new(),
            events: Vec::new(),
            wdr: false,
            timers: Timers::new(),
            usart: Usart::new(),
            adc: Adc::new(),
            spi: Spi::new(),
            twi: Twi::new(),
            eeprom: Eeprom::new(),
            watchdog: Watchdog::new(),
            sleeping: false,
            interrupt_delay: false,
        };
        cpu.reset();
        cpu
    }

    /// Loads Intel HEX text into flash, two little-endian bytes per word.
    ///
    /// `0xFF` holes inside the image read back as erased flash; an odd last
    /// byte is paired with `0xFF`. Flash past the image keeps what it had.
    pub fn load_hex(&mut self, text: &str) -> Result<(), LoadError> {
        let image = hex::parse_hex(text)?;
        if image.len() > self.flash.len() * 2 {
            return Err(LoadError::NotInFlash);
        }
        for (index, pair) in image.chunks(2).enumerate() {
            let high = pair.get(1).copied().unwrap_or(0xff);
            self.flash[index] = u16::from_le_bytes([pair[0], high]);
        }
        Ok(())
    }

    /// The reference reset: stack pointer to the top of SRAM, program counter
    /// to zero, queued events and flags dropped. Data memory is left as it is;
    /// a real reset leaves SRAM alone too, and the cycle counter keeps counting.
    pub fn reset(&mut self) {
        let sp = (self.data.len() - 1) as u16;
        self.set_data16(SP as u16, sp);
        self.pc = 0;
        self.pending.clear();
        self.events.clear();
        self.wdr = false;
        self.timers.reset();
        self.usart.reset(self.cycles, &mut self.data);
        self.adc.reset(&mut self.data);
        self.spi.reset(&mut self.data);
        self.twi.reset(&mut self.data);
        self.eeprom.reset(&mut self.data);
        self.watchdog.reset(&mut self.data);
        self.sleeping = false;
        self.interrupt_delay = false;
        // Pin states follow the registers; external input levels belong to the
        // circuit, not the core, so keep them across a reset. Data registers
        // are not cleared by a reset, so a pin that was an output stays one.
        for i in 0..3 {
            self.refresh_port_quiet(i);
        }
    }

    /// Runs whole instructions until at least `budget` cycles have elapsed and
    /// returns the cycles actually executed plus the pin changes they produced.
    ///
    /// Instructions are never split: asking for 1 cycle can cost 2 if the next
    /// instruction takes 2. The event timestamps say where each pin changed.
    /// A sleeping core with no enabled source able to wake it ([`Cpu::is_idle`])
    /// stops early, so `cycles` can be smaller than `budget`.
    pub fn run_cycles(&mut self, budget: u64) -> PinEvents {
        let start = self.cycles;
        let target = start.saturating_add(budget);
        while self.cycles < target && !self.is_idle() {
            self.step();
            self.flush_pending();
        }
        PinEvents {
            cycles: self.cycles - start,
            events: std::mem::take(&mut self.events),
        }
    }

    /// Stamps every queued pin change with the current cycle count and moves
    /// it into the event list.
    pub(crate) fn flush_pending(&mut self) {
        let at = self.cycles;
        for i in 0..self.pending.len() {
            let (pin, state) = self.pending[i];
            self.events.push(PinEvent { pin, state, at });
        }
        self.pending.clear();
    }

    /// How the pin is currently driven.
    pub fn pin_state(&self, pin: Pin) -> PinState {
        self.ports[pin.port.index()].state[pin.bit as usize]
    }

    /// Sets the level an external circuit puts on an input pin. Ignored for
    /// output pins, which the port drives itself. An edge on a pin a timer
    /// watches ticks its external clock or captures the counter.
    pub fn set_pin(&mut self, pin: Pin, high: bool) {
        let i = pin.port.index();
        let mask = 1u8 << pin.bit;
        let was = self.ports[i].input & mask != 0;
        if high {
            self.ports[i].input |= mask;
        } else {
            self.ports[i].input &= !mask;
        }
        self.refresh_port(i);
        if was != high {
            self.timer_pin_edge(pin, high);
        }
    }

    /// True once a `WDR` instruction or a watchdog timeout reset has occurred
    /// since the last check.
    pub fn take_watchdog_reset(&mut self) -> bool {
        let was = self.wdr;
        self.wdr = false;
        was
    }

    /// Whether `SLEEP` has stopped the core.
    pub fn sleeping(&self) -> bool {
        self.sleeping
    }

    /// Whether the core is asleep with no enabled interrupt able to wake it.
    pub fn is_idle(&self) -> bool {
        self.sleeping && !(self.interrupts_enabled() && self.any_interrupt_enabled())
    }

    /// The selected sleep mode from `SMCR`: 0 idle, 1 ADC noise reduction,
    /// 2 power-down, 3 power-save, 6 standby, 7 extended standby.
    pub fn sleep_mode(&self) -> u8 {
        (self.data[SMCR] >> 1) & 0x07
    }

    /// CPU cycles the core spends waking from the selected sleep mode.
    pub fn wake_cycles(&self) -> u64 {
        match self.sleep_mode() {
            0 | 1 | 6 | 7 => 4,
            _ => 16,
        }
    }

    pub(crate) fn sleep_enabled(&self) -> bool {
        self.data[SMCR] & 0x01 != 0
    }

    pub(crate) fn interrupts_enabled(&self) -> bool {
        self.data[SREG] & 0x80 != 0
    }

    pub(crate) fn data16(&self, addr: u16) -> u16 {
        let a = addr as usize;
        let lo = self.data.get(a).copied().unwrap_or(0);
        let hi = self.data.get(a + 1).copied().unwrap_or(0);
        u16::from_le_bytes([lo, hi])
    }

    pub(crate) fn set_data16(&mut self, addr: u16, value: u16) {
        let a = addr as usize;
        let [lo, hi] = value.to_le_bytes();
        if let Some(slot) = self.data.get_mut(a) {
            *slot = lo;
        }
        if let Some(slot) = self.data.get_mut(a + 1) {
            *slot = hi;
        }
    }

    pub(crate) fn sp(&self) -> u16 {
        self.data16(SP as u16)
    }

    pub(crate) fn set_sp(&mut self, value: u16) {
        self.set_data16(SP as u16, value);
    }

    /// A data-space read: plain memory reads return the storage byte; a UDR0
    /// read runs the receiver hook and pops the oldest buffered frame.
    pub(crate) fn read_data(&mut self, addr: u16) -> u8 {
        if addr == UDR0 {
            let value = self.usart.read_udr(self.cycles, &mut self.data);
            return value;
        }
        self.data.get(addr as usize).copied().unwrap_or(0)
    }

    /// A direct data-space write: `cpu.data[addr] = value`.
    pub(crate) fn set_ram(&mut self, addr: u16, value: u8) {
        if let Some(slot) = self.data.get_mut(addr as usize) {
            *slot = value;
        }
    }

    /// The word at a flash index, zero outside the array.
    pub(crate) fn flash_word(&self, index: u32) -> u16 {
        self.flash.get(index as usize).copied().unwrap_or(0)
    }

    /// One byte of flash, little-endian, as the LPM family sees it.
    pub(crate) fn flash_byte(&self, byte_addr: u32) -> u8 {
        let word = (byte_addr >> 1) as usize;
        match self.flash.get(word) {
            Some(w) if byte_addr & 1 == 0 => *w as u8,
            Some(w) => (*w >> 8) as u8,
            None => 0,
        }
    }
}
