//! The ATmega328P 10-bit ADC: reference and channel selection, single
//! conversions, free-running conversions, result registers and the conversion
//! complete interrupt.
//!
//! The host supplies one voltage per single-ended channel in volts; the board
//! feeds PC0..PC5 from the solver. A conversion samples its channel when it
//! starts (the reference's sample-and-hold point), takes 25 ADC clocks for the
//! first conversion after ADEN rises and 13 afterwards, and completes on the
//! CPU cycle grid at the prescaled ADC clock. Free-running conversions restart
//! from the completion instant so the cadence does not drift with when the CPU
//! checks the flag.

use crate::cpu::Cpu;

pub(crate) const ADCL: u16 = 0x78;
pub(crate) const ADCH: u16 = 0x79;
pub(crate) const ADCSRA: u16 = 0x7a;
pub(crate) const ADCSRB: u16 = 0x7b;
pub(crate) const ADMUX: u16 = 0x7c;
pub(crate) const DIDR0: u16 = 0x7e;

const ADPS_MASK: u8 = 0x07;
const ADIE: u8 = 0x08;
const ADIF: u8 = 0x10;
const ADATE: u8 = 0x20;
const ADSC: u8 = 0x40;
const ADEN: u8 = 0x80;
const STORED_MASK: u8 = ADEN | ADATE | ADIE | ADPS_MASK;

const MUX_MASK: u8 = 0x0f;
const ADLAR: u8 = 0x20;
const REFS_SHIFT: u8 = 6;
const REFS_MASK: u8 = 0x03;
const ADTS_MASK: u8 = 0x07;

const FIRST_CONVERSION_CLOCKS: u64 = 25;
const CONVERSION_CLOCKS: u64 = 13;
const TEMPERATURE_VOLTS: f64 = 0.378125;
const INTERNAL_REFERENCE_VOLTS: f64 = 1.1;
const CHANNELS: usize = 8;

const VECTOR: u16 = 21;

fn prescaler(adps: u8) -> u64 {
    match adps & ADPS_MASK {
        0 | 1 => 2,
        other => 1 << other,
    }
}

fn free_running(data: &[u8]) -> bool {
    let adcsra = data[ADCSRA as usize];
    adcsra & ADEN != 0 && adcsra & ADATE != 0 && data[ADCSRB as usize] & ADTS_MASK == 0
}

#[derive(Clone, Copy)]
struct Conversion {
    done_at: u64,
    value: u16,
}

/// ADC state that is not in the data-space image: injected channel voltages,
/// reference voltages, the in-flight conversion and the interrupt flag.
pub(crate) struct Adc {
    channels: [f64; CHANNELS],
    aref: f64,
    avcc: f64,
    conversion_clocks: u64,
    active: Option<Conversion>,
    adif: bool,
}

impl Adc {
    pub(crate) fn new() -> Self {
        Self {
            channels: [0.0; CHANNELS],
            aref: 5.0,
            avcc: 5.0,
            conversion_clocks: FIRST_CONVERSION_CLOCKS,
            active: None,
            adif: false,
        }
    }

    /// Restores the datasheet register defaults and drops any conversion.
    /// Channel and reference voltages belong to the circuit, so they survive
    /// a reset just as external pin levels do.
    pub(crate) fn reset(&mut self, data: &mut [u8]) {
        self.active = None;
        self.adif = false;
        self.conversion_clocks = FIRST_CONVERSION_CLOCKS;
        for addr in [ADCL, ADCH, ADCSRA, ADCSRB, ADMUX, DIDR0] {
            if let Some(slot) = data.get_mut(addr as usize) {
                *slot = 0;
            }
        }
    }

    pub(crate) fn set_channel(&mut self, channel: u8, volts: f64) {
        assert!(
            usize::from(channel) < CHANNELS,
            "ADC channel out of range"
        );
        self.channels[usize::from(channel)] = volts;
    }

    pub(crate) fn set_references(&mut self, aref: f64, avcc: f64) {
        self.aref = aref;
        self.avcc = avcc;
    }

    /// Recomputes the readable ADCSRA bits: stored configuration plus the
    /// composed ADSC and ADIF strobes.
    fn refresh(&self, data: &mut [u8]) {
        if data.len() <= ADCSRA as usize {
            return;
        }
        let mut value = data[ADCSRA as usize] & STORED_MASK;
        if self.active.is_some() {
            value |= ADSC;
        }
        if self.adif {
            value |= ADIF;
        }
        data[ADCSRA as usize] = value;
    }

    /// Stores a write to ADCSRA. ADSC and ADIF are strobes rather than stored
    /// bits: one written to ADSC starts a conversion, one written to ADIF
    /// clears the flag, and disabling ADEN aborts any in-flight conversion.
    pub(crate) fn write_control(&mut self, value: u8, now: u64, data: &mut [u8]) {
        let old = data[ADCSRA as usize];
        let was_enabled = old & ADEN != 0;
        let enabled = value & ADEN != 0;
        data[ADCSRA as usize] = value & STORED_MASK;
        if !was_enabled && enabled {
            self.conversion_clocks = FIRST_CONVERSION_CLOCKS;
        }
        if value & ADIF != 0 {
            self.adif = false;
        }
        if !enabled {
            self.active = None;
        } else if value & ADSC != 0 && self.active.is_none() {
            self.start_conversion(now, data);
        }
        self.refresh(data);
    }

    fn start_conversion(&mut self, now: u64, data: &[u8]) {
        let prescaler = prescaler(data[ADCSRA as usize] & ADPS_MASK);
        let value = self.sample(data);
        self.active = Some(Conversion {
            done_at: now + self.conversion_clocks * prescaler,
            value,
        });
    }

    /// Advances conversions to absolute cycle `now`, completing every
    /// conversion whose deadline has passed in completion order.
    pub(crate) fn advance(&mut self, now: u64, data: &mut [u8]) {
        let mut completed = false;
        while let Some(active) = self.active {
            if active.done_at > now {
                break;
            }
            self.active = None;
            self.conversion_clocks = CONVERSION_CLOCKS;
            self.write_result(active.value, data);
            self.adif = true;
            completed = true;
            if free_running(data) {
                self.start_conversion(active.done_at, data);
            }
        }
        if completed {
            self.refresh(data);
        }
    }

    /// Moves an in-flight deadline past a sleep stretch that stops the ADC
    /// clock, so paused cycles are not counted as conversion time.
    pub(crate) fn pause(&mut self, cycles: u64) {
        if let Some(active) = &mut self.active {
            active.done_at += cycles;
        }
    }

    fn sample(&self, data: &[u8]) -> u16 {
        let code = data[ADMUX as usize] & MUX_MASK;
        let voltage = match code {
            0..=7 => self.channels[usize::from(code)],
            8 => TEMPERATURE_VOLTS,
            14 => INTERNAL_REFERENCE_VOLTS,
            _ => 0.0,
        };
        let reference = self.reference_voltage(data);
        let scaled = (voltage / reference * 1024.0).floor();
        scaled.clamp(0.0, 1023.0) as u16
    }

    fn reference_voltage(&self, data: &[u8]) -> f64 {
        match (data[ADMUX as usize] >> REFS_SHIFT) & REFS_MASK {
            0 => self.aref,
            1 | 2 => self.avcc,
            _ => INTERNAL_REFERENCE_VOLTS,
        }
    }

    fn write_result(&self, value: u16, data: &mut [u8]) {
        let (low, high) = if data[ADMUX as usize] & ADLAR != 0 {
            (((value << 6) & 0xff) as u8, (value >> 2) as u8)
        } else {
            ((value & 0xff) as u8, ((value >> 8) & 0x03) as u8)
        };
        data[ADCL as usize] = low;
        data[ADCH as usize] = high;
    }

    pub(crate) fn pending_interrupt(&self, data: &[u8]) -> Option<u16> {
        let enabled = data.get(ADCSRA as usize).copied().unwrap_or(0) & ADIE != 0;
        (enabled && self.adif).then_some(VECTOR)
    }

    pub(crate) fn acknowledge(&mut self, data: &mut [u8]) {
        self.adif = false;
        self.refresh(data);
    }

    /// Whether an enabled conversion can still complete and interrupt while
    /// awake or in a sleep mode that keeps the ADC clock.
    pub(crate) fn can_wake(&self, data: &[u8]) -> bool {
        let adcsra = data.get(ADCSRA as usize).copied().unwrap_or(0);
        adcsra & ADIE != 0 && adcsra & ADEN != 0 && self.active.is_some()
    }
}

impl Cpu {
    /// Sets the voltage in volts the ADC reads on single-ended channel
    /// `channel` (0 to 7). The board drives channels 0 to 5 from PC0 to PC5.
    pub fn set_analog_voltage(&mut self, channel: u8, volts: f64) {
        self.adc.set_channel(channel, volts);
    }

    /// Sets the AREF and AVCC reference voltages in volts. Both default to
    /// 5 V; the internal reference is fixed at 1.1 V.
    pub fn set_analog_references(&mut self, aref: f64, avcc: f64) {
        self.adc.set_references(aref, avcc);
    }

    pub(crate) fn write_adc(&mut self, addr: u16, value: u8) -> bool {
        if addr != ADCSRA {
            return false;
        }
        self.adc
            .write_control(value, self.cycles, &mut self.data);
        true
    }

    pub(crate) fn advance_adc_to(&mut self, now: u64) {
        self.adc.advance(now, &mut self.data);
    }

    pub(crate) fn pause_adc(&mut self, cycles: u64) {
        self.adc.pause(cycles);
    }

    pub(crate) fn adc_pending_interrupt(&self) -> Option<u16> {
        self.adc.pending_interrupt(&self.data)
    }

    pub(crate) fn adc_acknowledge_interrupt(&mut self, vector: u16) {
        if vector == VECTOR {
            self.adc.acknowledge(&mut self.data);
        }
    }

    /// A pending flag can wake the core from any sleep mode; a still-running
    /// conversion can only wake it in idle or ADC noise reduction mode.
    pub(crate) fn adc_can_wake(&self) -> bool {
        self.adc_pending_interrupt().is_some()
            || (matches!(self.sleep_mode(), 0 | 1) && self.adc.can_wake(&self.data))
    }
}
