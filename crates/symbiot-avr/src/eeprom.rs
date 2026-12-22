//! The ATmega328P EEPROM: 1 KiB of non-volatile data with its address, data
//! and control registers, the two-step write protection, read access and the
//! EEPROM-ready interrupt.
//!
//! A read copies the selected byte into `EEDR` at once when no write is in
//! progress; the `EERE` strobe is not stored. A write requires `EEMPE` to
//! have armed the controller within the previous four CPU cycles; `EEPE` then
//! stays readable for the 54 400 cycles (3.4 ms at 16 MHz) the byte is being
//! written and clears when the write completes, which raises the ready
//! interrupt flag if `EERIE` is set. The `EEPM` mode bits are stored and read
//! back, but every write runs at the same fixed duration rather than splitting
//! into separate erase and write phases. The array resets to `0xff` and
//! survives a CPU reset.

use crate::cpu::Cpu;

pub(crate) const EECR: u16 = 0x3f;
pub(crate) const EEDR: u16 = 0x40;
pub(crate) const EEARL: u16 = 0x41;
pub(crate) const EEARH: u16 = 0x42;

const EERE: u8 = 0x01;
const EEPE: u8 = 0x02;
const EEMPE: u8 = 0x04;
const EERIE: u8 = 0x08;
const EEPM0: u8 = 0x10;
const EEPM1: u8 = 0x20;
const EECR_STORED: u8 = EERIE | EEPM0 | EEPM1;

const VECTOR: u16 = 22;
const SIZE: usize = 1024;
const ADDRESS_MASK: u16 = (SIZE - 1) as u16;
const ARM_CYCLES: u64 = 4;
const WRITE_CYCLES: u64 = 54_400;

pub(crate) struct Eeprom {
    control: u8,
    address: u16,
    memory: Vec<u8>,
    armed_until: u64,
    master_enable: bool,
    busy_until: u64,
    busy: bool,
    ready_flag: bool,
}

impl Eeprom {
    pub(crate) fn new() -> Self {
        Self {
            control: 0,
            address: 0,
            memory: vec![0xff; SIZE],
            armed_until: 0,
            master_enable: false,
            busy_until: 0,
            busy: false,
            ready_flag: false,
        }
    }

    /// Restores the datasheet register defaults and drops any armed or in-flight write;
    /// the non-volatile array keeps its contents.
    pub(crate) fn reset(&mut self, data: &mut [u8]) {
        self.control = 0;
        self.address = 0;
        self.armed_until = 0;
        self.master_enable = false;
        self.busy_until = 0;
        self.busy = false;
        self.ready_flag = false;
        for addr in [EECR, EEDR, EEARL, EEARH] {
            if let Some(slot) = data.get_mut(addr as usize) {
                *slot = 0;
            }
        }
    }

    pub(crate) fn memory(&self) -> &[u8] {
        &self.memory
    }

    pub(crate) fn memory_mut(&mut self) -> &mut [u8] {
        &mut self.memory
    }

    /// The 10-bit byte address selected by `EEARH:EEARL`.
    fn selected(&self) -> usize {
        usize::from(self.address & ADDRESS_MASK)
    }

    fn refresh(&self, data: &mut [u8]) {
        if data.len() <= EEARH as usize {
            return;
        }
        data[EECR as usize] = (self.control & EECR_STORED)
            | if self.master_enable { EEMPE } else { 0 }
            | if self.busy { EEPE } else { 0 };
        data[EEARL as usize] = self.address as u8;
        data[EEARH as usize] = (self.address >> 8) as u8;
    }

    pub(crate) fn write(&mut self, addr: u16, value: u8, now: u64, data: &mut [u8]) -> bool {
        match addr {
            EECR => self.write_control(value, now, data),
            EEARL => {
                self.address = (self.address & 0xff00) | u16::from(value);
            }
            EEARH => {
                let high = u16::from(value) & (ADDRESS_MASK >> 8);
                self.address = (self.address & 0x00ff) | (high << 8);
            }
            _ => return false,
        }
        self.refresh(data);
        true
    }

    fn write_control(&mut self, value: u8, now: u64, data: &mut[u8]) {
        self.control = value & EECR_STORED;
        if value & EEMPE != 0 {
            self.master_enable = true;
            self.armed_until = now + ARM_CYCLES;
        }
        if value & EEPE != 0 && self.master_enable && !self.busy {
            self.busy = true;
            self.busy_until = now + WRITE_CYCLES;
            self.master_enable = false;
        }
        // The read strobe completes at once and is never stored; it is ignored while a write holds the array.
        if value & EERE != 0 && !self.busy {
            let selected = self.selected();
            data[EEDR as usize] = self.memory[selected];
        }
    }

    pub(crate) fn advance(&mut self, now: u64, data: &mut [u8]) {
        let mut changed = false;
        if self.master_enable && now >= self.armed_until {
            self.master_enable = false;
            changed = true;
        }
        if self.busy && now >= self.busy_until {
            let selected = self.selected();
            self.memory[selected] = data[EEDR as usize];
            self.busy = false;
            self.ready_flag = true;
            changed = true;
        }
        if changed {
            self.refresh(data);
        }
    }

    pub(crate) fn pending_interrupt(&self) -> Option<u16> {
        let enabled = self.control & EERIE != 0;
        (enabled && self.ready_flag).then_some(VECTOR)
    }

    pub(crate) fn acknowledge(&mut self) {
        self.ready_flag = false;
    }

    pub(crate) fn can_wake(&self) -> bool {
        self.control & EERIE != 0 && (self.busy || self.ready_flag)
    }
}

impl Cpu {
    /// The 1 KiB EEPROM array, `0xff` at reset.
    pub fn eeprom_memory(&self) -> &[u8] {
        self.eeprom.memory()
    }

    /// Mutable access to the EEPROM array, so a host can preload or inspect
    /// stored data.
    pub fn eeprom_memory_mut(&mut self) -> &mut [u8] {
        self.eeprom.memory_mut()
    }

    pub(crate) fn write_eeprom(&mut self, addr: u16, value: u8) -> bool {
        let now = self.cycles;
        self.eeprom.write(addr, value, now, &mut self.data)
    }

    pub(crate) fn advance_eeprom_to(&mut self, now: u64) {
        self.eeprom.advance(now, &mut self.data);
    }

    pub(crate) fn eeprom_pending_interrupt(&self) -> Option<u16> {
        self.eeprom.pending_interrupt()
    }

    pub(crate) fn eeprom_acknowledge_interrupt(&mut self, vector: u16) {
        if vector == VECTOR {
            self.eeprom.acknowledge();
        }
    }

    /// The EEPROM keeps its own clock in every sleep mode, so a ready flag or
    /// a write that will raise one can wake the core from any mode.
    pub(crate) fn eeprom_can_wake(&self) -> bool {
        self.eeprom.can_wake()
    }
}