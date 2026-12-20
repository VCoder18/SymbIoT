//! USART0 in asynchronous mode: baud timing, transmit buffer and shifter,
//! two-level receive FIFO with buffered error flags, host RX injection and a
//! timestamped capture of transmitted bytes.
//!
//! Frame formats follow UCSR0C/UCSR0B: 5 to 9 data bits, optional parity in
//! the timing, and one or two stop bits. One bit lasts `(UBRR0 + 1) * 16`
//! CPU cycles, or `* 8` when U2X0 is set. A frame lasts one start bit, its
//! data bits, a parity bit when UPM1 is set, and its stop bits. The core runs
//! at 16 MHz, so `serial_baud` is `16_000_000 / (divider * (UBRR0 + 1))`.
//!
//! The transmitter has the data register and the shift register the datasheet
//! describes: writing UDR0 while the transmitter is idle loads the shifter at
//! once and leaves UDRE set; writing while the shifter is busy fills the
//! data register and clears UDRE; a third write is ignored. Clearing TXEN
//! stops accepting new bytes but lets pending frames finish.
//!
//! The receiver has a two-entry FIFO and a shift register. A host-injected
//! frame occupies the line for one frame time. A completed frame moves into
//! the FIFO when there is room; if both entries are full it waits in the
//! shift register, and a further frame starting while it waits raises DOR and
//! is dropped. Reading UDR0 pops the oldest entry and promotes a waiting
//! frame. Frame and parity errors travel with their FIFO entry.

use std::collections::VecDeque;

use crate::cpu::Cpu;

pub(crate) const UCSR0A: u16 = 0xc0;
pub(crate) const UCSR0B: u16 = 0xc1;
pub(crate) const UCSR0C: u16 = 0xc2;
pub(crate) const UBRR0L: u16 = 0xc4;
pub(crate) const UBRR0H: u16 = 0xc5;
pub(crate) const UDR0: u16 = 0xc6;

const RXC: u8 = 0x80;
const TXC: u8 = 0x40;
const UDRE: u8 = 0x20;
const FE: u8 = 0x10;
const DOR: u8 = 0x08;
const UPE: u8 = 0x04;
const U2X: u8 = 0x02;
const MPCM: u8 = 0x01;

const RXCIE: u8 = 0x80;
const TXCIE: u8 = 0x40;
const UDRIE: u8 = 0x20;
const RXEN: u8 = 0x10;
const TXEN: u8 = 0x08;
const UCSZ02: u8 = 0x04;
const RXB8: u8 = 0x02;
const TXB8: u8 = 0x01;

const UPM1: u8 = 0x20;
const USBS: u8 = 0x08;

const VECTOR_RX: u16 = 18;
const VECTOR_UDRE: u16 = 19;
const VECTOR_TXC: u16 = 20;

const CLOCK_HZ: u32 = 16_000_000;
const RX_FIFO_DEPTH: usize = 2;

/// One transmitted frame captured when its last stop bit finishes.
///
/// `value` is masked to the configured data width and `ninth` is the ninth
/// data bit in 9-bit mode only. `at` is the CPU cycle count at completion.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SerialByte {
    pub value: u8,
    pub ninth: bool,
    pub at: u64,
}

/// One asynchronous frame offered to the receiver by the host.
///
/// `frame_error` marks a bad first stop bit and `parity_error` a bad parity
/// bit; the latter is ignored unless parity checking is enabled. Both travel
/// with the frame through the receive FIFO.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SerialFrame {
    pub value: u8,
    pub ninth: bool,
    pub frame_error: bool,
    pub parity_error: bool,
}

impl SerialFrame {
    /// A clean frame with the given low eight data bits.
    pub fn byte(value: u8) -> Self {
        Self {
            value,
            ninth: false,
            frame_error: false,
            parity_error: false,
        }
    }
}

#[derive(Clone, Copy)]
struct TxData {
    value: u8,
    ninth: bool,
}

struct TxShift {
    value: u8,
    ninth: bool,
    done_at: u64,
}

#[derive(Clone, Copy)]
struct RxEntry {
    value: u8,
    ninth: bool,
    fe: bool,
    upe: bool,
}

enum RxStage {
    Receiving { done_at: u64 },
    Waiting,
}

struct RxShift {
    entry: RxEntry,
    stage: RxStage,
}

struct WireFrame {
    entry: RxEntry,
    start_at: u64,
    end_at: u64,
}

/// USART state that is not in the data-space image.
pub(crate) struct Usart {
    tx_shift: Option<TxShift>,
    tx_buffer: Option<TxData>,
    txc: bool,
    rx_fifo: VecDeque<RxEntry>,
    rx_shift: Option<RxShift>,
    rx_wire: VecDeque<WireFrame>,
    rx_wire_idle_at: u64,
    dor: bool,
    capture: Vec<SerialByte>,
}

impl Usart {
    pub(crate) fn new() -> Self {
        Self {
            tx_shift: None,
            tx_buffer: None,
            txc: false,
            rx_fifo: VecDeque::with_capacity(RX_FIFO_DEPTH),
            rx_shift: None,
            rx_wire: VecDeque::new(),
            rx_wire_idle_at: 0,
            dor: false,
            capture: Vec::new(),
        }
    }

    /// Restores the datasheet reset values and drops all pending work.
    pub(crate) fn reset(&mut self, now: u64, data: &mut [u8]) {
        self.tx_shift = None;
        self.tx_buffer = None;
        self.txc = false;
        self.rx_fifo.clear();
        self.rx_shift = None;
        self.rx_wire.clear();
        self.rx_wire_idle_at = now;
        self.dor = false;
        self.capture.clear();
        if data.len() > UDR0 as usize {
            data[UCSR0A as usize] = 0;
            data[UCSR0B as usize] = 0;
            data[UCSR0C as usize] = 0x06; // asynchronous, 8 data bits, no parity, 1 stop
            data[UBRR0L as usize] = 0;
            data[UBRR0H as usize] = 0;
            data[UDR0 as usize] = 0;
        }
        self.refresh(data);
    }

    /// Recomputes the readable flag bits in UCSR0A and RXB80 in UCSR0B.
    fn refresh(&mut self, data: &mut [u8]) {
        if data.len() <= UDR0 as usize {
            return;
        }
        let stored_a = data[UCSR0A as usize] & (U2X | MPCM);
        let parity_on = parity_enabled(data);
        let front = self.rx_fifo.front().copied();
        let mut a = stored_a;
        if front.is_some() {
            a |= RXC;
        }
        if self.txc {
            a |= TXC;
        }
        if self.tx_buffer.is_none() {
            a |= UDRE;
        }
        if let Some(entry) = front {
            if entry.fe {
                a |= FE;
            }
            if entry.upe && parity_on {
                a |= UPE;
            }
        }
        if self.dor {
            a |= DOR;
        }
        data[UCSR0A as usize] = a;
        let b = data[UCSR0B as usize] & !RXB8;
        data[UCSR0B as usize] = if front.is_some_and(|entry| entry.ninth) {
            b | RXB8
        } else {
            b
        };
    }

    /// Stores a write to one of the six USART registers.
    pub(crate) fn write(&mut self, addr: u16, value: u8, now: u64, data: &mut [u8]) {
        self.advance(now, data);
        match addr {
            UCSR0A => {
                data[UCSR0A as usize] = value & (U2X | MPCM);
                if value & TXC != 0 {
                    self.txc = false;
                }
            }
            UCSR0B => {
                let was_rxen = data[UCSR0B as usize] & RXEN != 0;
                data[UCSR0B as usize] = value & !RXB8;
                if was_rxen && value & RXEN == 0 {
                    self.rx_fifo.clear();
                    self.rx_shift = None;
                    self.rx_wire.clear();
                    self.rx_wire_idle_at = now;
                    self.dor = false;
                }
            }
            UCSR0C => data[UCSR0C as usize] = value,
            UBRR0L => data[UBRR0L as usize] = value,
            UBRR0H => data[UBRR0H as usize] = value & 0x0f,
            // Accepted only with the transmitter enabled and its data
            // register empty (UDRE set).
            UDR0 if data[UCSR0B as usize] & TXEN != 0 && self.tx_buffer.is_none() => {
                let bits = data_bits(data);
                let frame = TxData {
                    value: value & data_mask(bits),
                    ninth: bits == 9 && data[UCSR0B as usize] & TXB8 != 0,
                };
                if self.tx_shift.is_none() {
                    self.tx_shift = Some(TxShift {
                        value: frame.value,
                        ninth: frame.ninth,
                        done_at: now + frame_cycles(data),
                    });
                } else {
                    self.tx_buffer = Some(frame);
                }
                self.txc = false;
            }
            _ => {}
        }
        self.refresh(data);
    }

    /// Reads UDR0, popping the oldest received frame.
    pub(crate) fn read_udr(&mut self, now: u64, data: &mut [u8]) -> u8 {
        self.advance(now, data);
        let value = if data[UCSR0B as usize] & RXEN == 0 {
            0
        } else {
            match self.rx_fifo.pop_front() {
                Some(entry) => {
                    self.promote_waiting();
                    entry.value
                }
                None => 0,
            }
        };
        self.refresh(data);
        if data.len() > UDR0 as usize {
            data[UDR0 as usize] = value;
        }
        value
    }

    /// Moves a completed frame out of the shift register into a free FIFO slot.
    fn promote_waiting(&mut self) {
        if self.rx_fifo.len() < RX_FIFO_DEPTH
            && self
                .rx_shift
                .as_ref()
                .is_some_and(|shift| matches!(shift.stage, RxStage::Waiting))
        {
            let shift = self.rx_shift.take().expect("checked above");
            self.rx_fifo.push_back(shift.entry);
            self.dor = false;
        }
    }

    /// Schedules one host-injected frame back to back on the RxD line.
    pub(crate) fn receive_frame(&mut self, frame: SerialFrame, now: u64, data: &[u8]) {
        if data.len() <= UDR0 as usize || data[UCSR0B as usize] & RXEN == 0 {
            return;
        }
        let bits = data_bits(data);
        let entry = RxEntry {
            value: frame.value & data_mask(bits),
            ninth: bits == 9 && frame.ninth,
            fe: frame.frame_error,
            upe: frame.parity_error && parity_enabled(data),
        };
        let start_at = now.max(self.rx_wire_idle_at);
        let end_at = start_at + frame_cycles(data);
        self.rx_wire_idle_at = end_at;
        self.rx_wire.push_back(WireFrame {
            entry,
            start_at,
            end_at,
        });
    }

    /// Advances the transmitter and receiver to absolute cycle `now`.
    ///
    /// Events run in cycle order; at the same cycle a transmit completion
    /// runs before a receive completion, which runs before a frame starts on
    /// the RxD line, so a frame finishing exactly as the next one starts is
    /// already sitting in the buffer when the new start bit arrives.
    pub(crate) fn advance(&mut self, now: u64, data: &mut [u8]) {
        let mut ran = false;
        loop {
            let tx_at = self.tx_shift.as_ref().map(|shift| shift.done_at);
            let rx_done = match self.rx_shift.as_ref() {
                Some(RxShift {
                    stage: RxStage::Receiving { done_at },
                    ..
                }) => Some(*done_at),
                _ => None,
            };
            let wire_at = self.rx_wire.front().map(|frame| frame.start_at);
            let next = [(tx_at, 0u8), (rx_done, 1), (wire_at, 2)]
                .into_iter()
                .filter_map(|(at, kind)| {
                    let at = at?;
                    (at <= now).then_some((at, kind))
                })
                .min();
            let Some((_, kind)) = next else {
                break;
            };
            ran = true;
            match kind {
                0 => self.finish_tx_frame(data),
                1 => self.finish_rx_frame(),
                _ => self.start_wire_frame(data),
            }
        }
        // Untouched USART registers are plain memory to programs that never
        // drive the peripheral, so only refresh the image when a frame event
        // actually changed a flag.
        if ran {
            self.refresh(data);
        }
    }

    /// Moves every in-flight deadline forward by `cycles` for a sleep mode
    /// that stops the USART clock, so the paused time is not counted.
    pub(crate) fn pause(&mut self, cycles: u64) {
        if let Some(shift) = &mut self.tx_shift {
            shift.done_at += cycles;
        }
        if let Some(shift) = &mut self.rx_shift {
            if let RxStage::Receiving { done_at } = &mut shift.stage {
                *done_at += cycles;
            }
        }
        for frame in &mut self.rx_wire {
            frame.start_at += cycles;
            frame.end_at += cycles;
        }
        self.rx_wire_idle_at += cycles;
    }

    fn finish_tx_frame(&mut self, data: &mut [u8]) {
        let Some(shift) = self.tx_shift.take() else {
            return;
        };
        self.capture.push(SerialByte {
            value: shift.value,
            ninth: shift.ninth,
            at: shift.done_at,
        });
        if let Some(next) = self.tx_buffer.take() {
            self.tx_shift = Some(TxShift {
                value: next.value,
                ninth: next.ninth,
                done_at: shift.done_at + frame_cycles(data),
            });
        } else {
            self.txc = true;
        }
    }

    fn finish_rx_frame(&mut self) {
        let Some(mut shift) = self.rx_shift.take() else {
            return;
        };
        if self.rx_fifo.len() < RX_FIFO_DEPTH {
            self.rx_fifo.push_back(shift.entry);
            self.dor = false;
        } else {
            shift.stage = RxStage::Waiting;
            self.rx_shift = Some(shift);
        }
    }

    fn start_wire_frame(&mut self, data: &mut [u8]) {
        let Some(wire) = self.rx_wire.pop_front() else {
            return;
        };
        if data.len() <= UDR0 as usize || data[UCSR0B as usize] & RXEN == 0 {
            return;
        }
        if self.rx_shift.is_some() {
            // Both buffer entries are full and a frame is still waiting in the
            // shift register: the start bit raises DOR and the new frame is lost.
            self.dor = true;
            return;
        }
        self.rx_shift = Some(RxShift {
            entry: wire.entry,
            stage: RxStage::Receiving {
                done_at: wire.end_at,
            },
        });
    }

    pub(crate) fn pending_interrupt(&self, data: &[u8]) -> Option<u16> {
        if data.len() <= UDR0 as usize {
            return None;
        }
        let a = data[UCSR0A as usize];
        let b = data[UCSR0B as usize];
        let mut pending: Option<u16> = None;
        for (enabled, flag, vector) in [
            (RXCIE, RXC, VECTOR_RX),
            (UDRIE, UDRE, VECTOR_UDRE),
            (TXCIE, TXC, VECTOR_TXC),
        ] {
            if b & enabled != 0 && a & flag != 0 {
                pending = Some(pending.map_or(vector, |current| current.min(vector)));
            }
        }
        pending
    }

    pub(crate) fn acknowledge_txc(&mut self, data: &mut [u8]) {
        self.txc = false;
        self.refresh(data);
    }

    /// Whether an enabled USART interrupt can still complete while asleep in
    /// idle mode (the only sleep mode that keeps the USART clocked).
    pub(crate) fn can_wake(&self, data: &[u8]) -> bool {
        if data.len() <= UDR0 as usize {
            return false;
        }
        let a = data[UCSR0A as usize];
        let b = data[UCSR0B as usize];
        let rx = b & RXCIE != 0
            && (b & RXEN != 0
                || a & RXC != 0
                || self.rx_shift.is_some()
                || !self.rx_wire.is_empty());
        let udre = b & UDRIE != 0
            && (a & UDRE != 0 || self.tx_shift.is_some() || self.tx_buffer.is_some());
        let txc = b & TXCIE != 0
            && (a & TXC != 0 || self.tx_shift.is_some() || self.tx_buffer.is_some());
        rx || udre || txc
    }

    pub(crate) fn capture(&self) -> &[SerialByte] {
        &self.capture
    }

    pub(crate) fn take_capture(&mut self) -> Vec<SerialByte> {
        std::mem::take(&mut self.capture)
    }
}

pub(crate) fn is_register(addr: u16) -> bool {
    matches!(addr, UCSR0A | UCSR0B | UCSR0C | UBRR0L | UBRR0H | UDR0)
}

fn ubrr(data: &[u8]) -> u64 {
    if data.len() <= UBRR0H as usize {
        return 0;
    }
    let high = u64::from(data[UBRR0H as usize] & 0x0f);
    let low = u64::from(data[UBRR0L as usize]);
    (high << 8) | low
}

fn bit_cycles(data: &[u8]) -> u64 {
    let divider = if data.len() > UCSR0A as usize && data[UCSR0A as usize] & U2X != 0 {
        8
    } else {
        16
    };
    divider * (ubrr(data) + 1)
}

fn data_bits(data: &[u8]) -> u8 {
    if data.len() <= UCSR0B as usize {
        return 8;
    }
    let c = if data.len() > UCSR0C as usize {
        data[UCSR0C as usize]
    } else {
        0
    };
    let code = ((c >> 1) & 0x03) | (data[UCSR0B as usize] & UCSZ02);
    match code {
        0 => 5,
        1 => 6,
        2 => 7,
        3 => 8,
        _ => 9,
    }
}

fn data_mask(bits: u8) -> u8 {
    if bits >= 8 {
        0xff
    } else {
        (1u16 << bits) as u8 - 1
    }
}

fn parity_enabled(data: &[u8]) -> bool {
    data.len() > UCSR0C as usize && data[UCSR0C as usize] & UPM1 != 0
}

fn stop_bits(data: &[u8]) -> u64 {
    if data.len() > UCSR0C as usize && data[UCSR0C as usize] & USBS != 0 {
        2
    } else {
        1
    }
}

fn frame_bits(data: &[u8]) -> u64 {
    let mut bits = 1 + u64::from(data_bits(data)) + stop_bits(data);
    if parity_enabled(data) {
        bits += 1;
    }
    bits
}

fn frame_cycles(data: &[u8]) -> u64 {
    bit_cycles(data) * frame_bits(data)
}

impl Cpu {
    /// Configured asynchronous baud rate at the core's 16 MHz clock.
    pub fn serial_baud(&self) -> u32 {
        let divider = if self.data[UCSR0A as usize] & U2X != 0 {
            8
        } else {
            16
        };
        (u64::from(CLOCK_HZ) / (divider * (ubrr(&self.data) + 1))) as u32
    }

    /// CPU cycles one complete frame occupies with the current format.
    pub fn serial_frame_cycles(&self) -> u64 {
        frame_cycles(&self.data)
    }

    /// Transmitted frames captured so far, oldest first.
    pub fn serial_capture(&self) -> &[SerialByte] {
        self.usart.capture()
    }

    /// Drains the transmitted-frame capture log.
    pub fn take_serial_capture(&mut self) -> Vec<SerialByte> {
        self.usart.take_capture()
    }

    /// Queues one clean host frame for the receiver. Back-to-back calls occupy
    /// consecutive frame times on the simulated RxD line.
    pub fn serial_receive(&mut self, value: u8) {
        self.serial_receive_frame(SerialFrame::byte(value));
    }

    /// Queues one host frame with explicit ninth bit and error flags.
    pub fn serial_receive_frame(&mut self, frame: SerialFrame) {
        self.advance_usart_to(self.cycles);
        self.usart.receive_frame(frame, self.cycles, &self.data);
    }

    pub(crate) fn advance_usart_to(&mut self, now: u64) {
        self.usart.advance(now, &mut self.data);
    }

    pub(crate) fn pause_usart(&mut self, cycles: u64) {
        self.usart.pause(cycles);
    }

    pub(crate) fn write_usart(&mut self, addr: u16, value: u8) -> bool {
        if !is_register(addr) {
            return false;
        }
        self.usart.write(addr, value, self.cycles, &mut self.data);
        true
    }

    pub(crate) fn usart_pending_interrupt(&self) -> Option<u16> {
        self.usart.pending_interrupt(&self.data)
    }

    pub(crate) fn usart_acknowledge_interrupt(&mut self, vector: u16) -> bool {
        if vector == VECTOR_TXC {
            self.usart.acknowledge_txc(&mut self.data);
            return true;
        }
        false
    }

    pub(crate) fn usart_can_wake(&self) -> bool {
        self.sleep_mode() == 0 && self.usart.can_wake(&self.data)
    }
}
