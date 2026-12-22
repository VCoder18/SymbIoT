//! The ATmega328P SPI controller in master mode:
//! The control, status and data registers, the clock-rate table, write-collision detection,
//! one byte transfer at a time and the transfer-complete interrupt.
//!
//! A transfer is eight SPI clocks; each clock is one CPU cycle divided by a prescaler chosen by `SPR1:0` and `SPI2X`.
//! The received byte is whatever the host queued for the transfer (`0xff` when the queue is empty, as if MISO were pulled up).
//! The electrical SPI pins are not modelled here.

use std::collections::VecDeque;

use crate::cpu::Cpu;

pub(crate) const SPCR: u16 = 0x4c;
pub(crate) const SPSR: u16 = 0x4d;
pub(crate) const SPDR: u16 = 0x4e;

const SPIE: u8 = 0x80;
const SPE: u8 = 0x40;
const SPIF: u8 = 0x80;
const WCOL: u8 = 0x40;
const SPI2X: u8 = 0x01;
const SPR_MASK: u8 = 0x03;

const VECTOR: u16 = 17;
const BITS_PER_BYTE: u64 = 8;
const IDLE_MISO: u8 = 0xff;

#[derive(Clone, Copy)]
struct Transfer {
    deadline: u64,
    received: u8,
}

pub(crate) struct Spi {
    active: Option<Transfer>,
    miso: VecDeque<u8>,
    transmitted: Vec<u8>,
}

impl Spi {
    pub(crate) fn new() -> Self {
        Self {
            active: None,
            miso: VecDeque::new(),
            transmitted: Vec::new(),
        }
    }

    /// Restores the datasheet reset values and abandons any transfer in flight;
    /// the host queues and capture clear with the reset.
    pub(crate) fn reset(&mut self, data: &mut [u8]) {
        self.active = None;
        self.miso.clear();
        self.transmitted.clear();
        for addr in [SPCR, SPSR, SPDR] {
            if let Some(slot) = data.get_mut(addr as usize) {
                *slot = 0;
            }
        }
    }

    pub(crate) fn receive(&mut self, byte: u8) {
        self.miso.push_back(byte);
    }

    pub(crate) fn transmitted(&self) -> &[u8] {
        &self.transmitted
    }

    pub(crate) fn take_transmitted(&mut self) -> Vec<u8> {
        std::mem::take(&mut self.transmitted)
    }

    /// Writes SPSR as an ordinary store; a written one in SPIF clears the flag and writing zero leaves it clear.
    pub(crate) fn write_status(&mut self, value: u8, data: &mut[u8]) {
        data[SPSR as usize] = value & !SPIF;
    }

    /// Writes SPDR. When the controller is disabled the write is an ordinary store;
    /// while a transfer is in flight it is a write collision and the data register keeps its byte;
    /// otherwise it clears the flags and starts the next transfer. Returns true when the write was consumed here.
    pub(crate) fn write_data(&mut self, value: u8, now: u64, data: &mut [u8]) -> bool {
        if data[SPCR as usize] & SPE == 0 {
            return false;
        }
        if self.active.is_some() {
            data[SPSR as usize] |= WCOL;
            return true;
        }
        data[SPSR as usize] &= !(WCOL | SPIF);
        self.transmitted.push(value);
        self.active = Some(Transfer {
            deadline: now + transfer_cycles(data),
            received: self.miso.pop_front().unwrap_or(IDLE_MISO),
        });
        true
    }

    pub(crate) fn advance(&mut self, now: u64, data: &mut [u8]) {
        let Some(transfer) = self.active else {
            return;
        };
        if now < transfer.deadline {
            return;
        }
        data[SPDR as usize] = transfer.received;
        data[SPSR as usize] |= SPIF;
        self.active = None;
    }

    pub(crate) fn pause(&mut self, cycles: u64) {
        if let Some(transfer) = &mut self.active {
            transfer.deadline += cycles;
        }
    }

    pub(crate) fn pending_interrupt(&self, data: &[u8]) -> Option<u16> {
        let enabled = data[SPCR as usize] & SPIE != 0;
        let flagged = data[SPSR as usize] & SPIF != 0;
        (enabled && flagged).then_some(VECTOR)
    }

    pub(crate) fn acknowledge(&mut self, data: &mut [u8]) {
        data[SPSR as usize] &= !SPIF;
    }

    pub(crate) fn can_wake(&self, data: &[u8]) -> bool {
        data[SPCR as usize] & SPIE != 0 && self.active.is_some()
    }
}

/// CPU cycles per SPI clock: base divisor 4, or 2 when SPI2X is set, times 1, 4, 16 or 32 from SPR1:0.
fn clock_divider(data: &[u8]) -> u64 {
    let base = if data[SPSR as usize] & SPI2X != 0 {
        2
    } else {
        4
    };
    let factor = match data[SPCR as usize] & SPR_MASK {
        0 => 1,
        1 => 4,
        2 => 16,
        _ => 32,
    };
    base * factor
}

fn transfer_cycles(data: &[u8]) -> u64 {
    BITS_PER_BYTE * clock_divider(data)
}

impl Cpu {
    /// Queues the byte the next SPI transfer receives on MISO.
    pub fn spi_receive(&mut self, value: u8) {
        self.spi.receive(value);
    }

    /// The bytes the SPI controller has transmitted since reset or the last
    /// take.
    pub fn spi_capture(&self) -> &[u8] {
        self.spi.transmitted()
    }

    pub fn take_spi_capture(&mut self) -> Vec<u8> {
        self.spi.take_transmitted()
    }

    pub(crate) fn write_spi(&mut self, addr: u16, value: u8) -> bool {
        match addr {
            SPSR => {
                self.spi.write_status(value, &mut self.data);
                true
            }
            SPDR => {
                let now = self.cycles;
                self.spi.write_data(value, now, &mut self.data)
            }
            _ => false,
        }
    }

    pub(crate) fn advance_spi_to(&mut self, now: u64) {
        self.spi.advance(now, &mut self.data);
    }

    pub(crate) fn pause_spi(&mut self, cycles: u64) {
        self.spi.pause(cycles);
    }

    pub(crate) fn spi_pending_interrupt(&self) -> Option<u16> {
        self.spi.pending_interrupt(&self.data)
    }

    pub(crate) fn spi_acknowledge_interrupt(&mut self, vector: u16) {
        if vector == VECTOR {
            self.spi.acknowledge(&mut self.data);
        }
    }

    /// A raised SPIF wakes the core from any sleep mode; a transfer in flight
    /// can only finish while idle mode keeps the SPI clock running.
    pub(crate) fn spi_can_wake(&self) -> bool {
        self.spi_pending_interrupt().is_some()
            || (self.sleep_mode() == 0 && self.spi.can_wake(&self.data))
    }
}