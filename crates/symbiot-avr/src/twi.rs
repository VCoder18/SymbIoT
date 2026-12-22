//! The ATmega328P TWI (I2C) controller in master mode:
//! the control, status, data and bit-rate registers, the SCL period,
//! and the master-only phase machine for START, repeated START, address, data transmit and data receive.
//!
//! One SCL period is `16 + 2 * TWBR * 4^TWPS` CPU cycles; an address or data byte takes nine periods
//! (eight bits plus the acknowledge clock) and a START or STOP takes one.
//! The far end of the bus is a host queue of bytes for master reads (`0xff` when empty)
//! and a capture of completed master writes, each recorded with its 7-bit address so a display stream can be decoded.
//! Slave mode, arbitration loss and clock stretching are not modelled.

use std::collections::VecDeque;

use crate::cpu::Cpu;

pub(crate) const TWBR: u16 = 0xb8;
pub(crate) const TWSR: u16 = 0xb9;
pub(crate) const TWAR: u16 = 0xba;
pub(crate) const TWDR: u16 = 0xbb;
pub(crate) const TWCR: u16 = 0xbc;
pub(crate) const TWAMR: u16 = 0xbd;

const TWINT: u8 = 0x80;
const TWEA: u8 = 0x40;
const TWSTA: u8 = 0x20;
const TWSTO: u8 = 0x10;
const TWEN: u8 = 0x04;
const TWIE: u8 = 0x01;
const TWS_MASK: u8 = 0xf8;

const STATUS_IDLE: u8 = 0xf8;
const STATUS_START: u8 = 0x08;
const STATUS_REPEATED_START: u8 = 0x10;
const STATUS_SLAW_ACK: u8 = 0x18;
const STATUS_SLA_ACK: u8 = 0x40;
const STATUS_DATA_SENT_ACK: u8 = 0x28;
const STATUS_DATA_RECEIVED_ACK: u8 = 0x50;
const STATUS_DATA_RECEIVED_NACK: u8 = 0x58;

const VECTOR: u16 = 24;
const BYTE_PERIODS: u64 = 9;
const IDLE_READ: u8 = 0xff;

/// One completed master-write transaction: the 7-bit address and the data
/// bytes sent after it before a STOP or a repeated START.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TwiWrite {
    pub address: u8,
    pub data: Vec<u8>,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Phase {
    Idle,
    Started,
    Transmit,
    Receive,
}

#[derive(Clone, Copy)]
enum Action {
    Start,
    Address { read: bool },
    Transmit(u8),
    Receive { ack: bool },
    Stop,
}

pub(crate) struct Twi {
    twbr: u8,
    twsr: u8,
    twar: u8,
    twdr: u8,
    twcr: u8,
    twamr: u8,
    status: u8,
    phase: Phase,
    address: u8,
    buffer: Vec<u8>,
    twint: bool,
    pending: Option<Action>,
    deadline: u64,
    repeated: bool,
    read_bytes: VecDeque<u8>,
    written: Vec<TwiWrite>,
}

impl Twi {
    pub(crate) fn new() -> Self {
        Self {
            twbr: 0,
            twsr: 0,
            twar: 0xfe,
            twdr: 0xff,
            twcr: 0,
            twamr: 0,
            status: STATUS_IDLE,
            phase: Phase::Idle,
            address: 0,
            buffer: Vec::new(),
            twint: false,
            pending: None,
            deadline: 0,
            repeated: false,
            read_bytes: VecDeque::new(),
            written: Vec::new(),
        }
    }

    /// Restores the datasheet reset values and drops any pending bus action,
    /// queued read bytes and recorded writes.
    pub(crate) fn reset(&mut self, data: &mut [u8]) {
        self.twbr = 0;
        self.twsr = 0;
        self.twar = 0xfe;
        self.twdr = 0xff;
        self.twcr = 0;
        self.twamr = 0;
        self.status = STATUS_IDLE;
        self.phase = Phase::Idle;
        self.address = 0;
        self.buffer.clear();
        self.twint = false;
        self.pending = None;
        self.deadline = 0;
        self.repeated = false;
        self.read_bytes.clear();
        self.written.clear();
        self.refresh(data);
    }

    pub(crate) fn receive(&mut self, value: u8) {
        self.read_bytes.push_back(value);
    }

    pub(crate) fn written(&self) -> &[TwiWrite] {
        &self.written
    }

    pub(crate) fn take_written(&mut self) -> Vec<TwiWrite> {
        std::mem::take(&mut self.written)
    }

    /// One SCL period in CPU cycles: `16 + 2 * TWBR * 4^TWPS`.
    fn period_cycles(&self) -> u64 {
        let prescale = 1u64 << (2 * u64::from(self.twsr & 0x03));
        16 + 2 * u64::from(self.twbr) * prescale
    }

    pub(crate) fn write(&mut self, addr: u16, value: u8, now: u64, data: &mut [u8]) -> bool {
        match addr {
            TWBR => self.twbr = value,
            TWSR => self.twsr = value & 0x03,
            TWAR => self.twar = value,
            TWDR => self.twdr = value,
            TWCR => self.write_control(value, now),
            TWAMR => self.twamr = value,
            _ => return false,
        }
        self.refresh(data);
        true
    }

    fn write_control(&mut self, value: u8, now: u64) {
        let clear_twint = value & TWINT != 0;
        let enabled = value & TWEN != 0;
        let stop = value & TWSTO != 0;
        let start = value & TWSTA != 0;
        self.twcr = value & 0x6f;

        if !enabled {
            self.finish_write();
            self.phase = Phase::Idle;
            self.twint = false;
            self.status = STATUS_IDLE;
            self.pending = None;
            self.deadline = 0;
            return;
        }
        if !clear_twint {
            return;
        }
        self.twint = false;

        if stop {
            self.pending = Some(Action::Stop);
            self.deadline = now + self.period_cycles();
            return;
        }
        if start {
            // A repeated START ends the write in progress,
            // so its bytes reach the device before the next transfer begins.
            self.finish_write();
            self.repeated = self.phase != Phase::Idle;
            self.pending = Some(Action::Start);
            self.deadline = now + self.period_cycles();
            return;
        }

        match self.phase {
            Phase::Started => {
                let read = self.twdr & 0x01 != 0;
                self.address = self.twdr >> 1;
                self.pending = Some(Action::Address { read });
                self.deadline = now + self.period_cycles() * BYTE_PERIODS;
            }
            Phase::Transmit => {
                self.pending = Some(Action::Transmit(self.twdr));
                self.deadline = now + self.period_cycles() * BYTE_PERIODS;
            }
            Phase::Receive => {
                let ack = value & TWEA != 0;
                self.pending = Some(Action::Receive { ack });
                self.deadline = now + self.period_cycles() * BYTE_PERIODS;
            }
            Phase::Idle => {
                self.status = STATUS_IDLE;
                self.twint = false;
            }
        }
    }

    pub(crate) fn advance(&mut self, now: u64, data: &mut [u8]) {
        let Some(action) = self.pending else {
            return;
        };
        if now < self.deadline {
            return;
        }
        self.pending = None;
        self.complete(action);
        self.refresh(data);
    }

    fn complete(&mut self, action: Action) {
        match action {
            Action::Start => {
                let repeated = self.repeated;
                self.repeated = false;
                self.buffer.clear();
                self.phase = Phase::Started;
                self.status = if repeated {
                    STATUS_REPEATED_START
                } else {
                    STATUS_START
                };
                self.twint = true;
            }
            Action::Address { read } => {
                self.buffer.clear();
                if read {
                    // SLA+R sets the status now;
                    // the first data byte arrives on the next read strobe, not on the address itself.
                    self.phase = Phase::Receive;
                    self.status = STATUS_SLA_ACK;
                } else {
                    self.phase = Phase::Transmit;
                    self.status = STATUS_SLAW_ACK;
                }
                self.twint = true;
            }
            Action::Transmit(byte) => {
                self.buffer.push(byte);
                self.status = STATUS_DATA_SENT_ACK;
                self.twint = true;
            }
            Action::Receive { ack } => {
                self.load_received_byte();
                self.status = if ack {
                    STATUS_DATA_RECEIVED_ACK
                } else {
                    STATUS_DATA_RECEIVED_NACK
                };
                self.twint = true;
            }
            Action::Stop => {
                self.finish_write();
                self.phase = Phase::Idle;
                self.status = STATUS_IDLE;
                self.twint = false;
            }
        }
    }

    fn load_received_byte(&mut self) {
        self.twdr = self.read_bytes.pop_front().unwrap_or(IDLE_READ);
    }

    fn finish_write(&mut self) {
        if self.phase == Phase::Transmit && !self.buffer.is_empty() {
            self.written.push(TwiWrite {
                address: self.address,
                data: std::mem::take(&mut self.buffer),
            });
        }
        self.buffer.clear();
    }

    pub(crate) fn pause(&mut self, cycles: u64) {
        if self.pending.is_some() {
            self.deadline += cycles;
        }
    }

    pub(crate) fn pending_interrupt(&self) -> Option<u16> {
        let enabled = self.twcr & TWIE != 0;
        (enabled && self.twint).then_some(VECTOR)
    }

    pub(crate) fn acknowledge_interrupt(&mut self, data: &mut [u8]) {
        self.twint = false;
        self.refresh(data);
    }

    pub(crate) fn can_wake(&self) -> bool {
        self.twcr & TWIE != 0 && (self.twint || self.pending.is_some())
    }

    fn refresh(&self, data: &mut [u8]) {
        if data.len() <= TWAMR as usize {
            return;
        }
        data[TWBR as usize] = self.twbr;
        data[TWSR as usize] = (self.status & TWS_MASK) | (self.twsr & 0x03);
        data[TWAR as usize] = self.twar;
        data[TWDR as usize] = self.twdr;
        data[TWCR as usize] = (self.twcr & 0x7f) | if self.twint { TWINT } else { 0 };
        data[TWAMR as usize] = self.twamr;
    }
}

impl Cpu {
    /// Queues one byte the next master read receives from the far end of the
    /// bus; when the queue is empty reads see `0xff`.
    pub fn twi_receive(&mut self, value: u8) {
        self.twi.receive(value);
    }

    /// Completed master-write transactions since reset or the last take.
    pub fn twi_capture(&self) -> &[TwiWrite] {
        self.twi.written()
    }

    pub fn take_twi_capture(&mut self) -> Vec<TwiWrite> {
        self.twi.take_written()
    }

    pub(crate) fn write_twi(&mut self, addr: u16, value: u8) -> bool {
        let now = self.cycles;
        self.twi.write(addr, value, now, &mut self.data)
    }

    pub(crate) fn advance_twi_to(&mut self, now: u64) {
        self.twi.advance(now, &mut self.data);
    }

    pub(crate) fn pause_twi(&mut self, cycles: u64) {
        self.twi.pause(cycles);
    }

    pub(crate) fn twi_pending_interrupt(&self) -> Option<u16> {
        self.twi.pending_interrupt()
    }

    pub(crate) fn twi_acknowledge_interrupt(&mut self, vector: u16) {
        if vector == VECTOR {
            self.twi.acknowledge_interrupt(&mut self.data);
        }
    }

    /// A raised TWINT wakes the core from any sleep mode; a bus action in
    /// flight can only finish while idle mode keeps the TWI clock running.
    pub(crate) fn twi_can_wake(&self) -> bool {
        self.twi_pending_interrupt().is_some()
            || (self.sleep_mode() == 0 && self.twi.can_wake())
    }
}