use crate::cpu::{Cpu, Pin, PinState, Port};

/// Per-port state that is not in the data-space image: the external input
/// levels, the last state reported for each pin, and the timer compare-output
/// overrides that take priority over `PORTx`.
#[derive(Debug, Clone, Copy)]
pub(crate) struct PortState {
    pub input: u8,
    pub state: [PinState; 8],
    pub override_mask: u8,
    pub override_value: u8,
}

impl PortState {
    pub(crate) fn new() -> Self {
        Self {
            input: 0,
            state: [PinState::Input; 8],
            override_mask: 0,
            override_value: 0,
        }
    }
}

/// Register addresses of the three ports: (PIN, DDR, PORT).
const PORTS: [(u16, u16, u16); 3] = [
    (0x23, 0x24, 0x25), // B
    (0x26, 0x27, 0x28), // C
    (0x29, 0x2a, 0x2b), // D
];

const PORT_IDS: [Port; 3] = [Port::B, Port::C, Port::D];

enum Reg {
    Pin,
    Ddr,
    Port,
}

fn port_reg(addr: u16) -> Option<(usize, Reg)> {
    for (i, &(pin, ddr, port)) in PORTS.iter().enumerate() {
        if addr == pin {
            return Some((i, Reg::Pin));
        }
        if addr == ddr {
            return Some((i, Reg::Ddr));
        }
        if addr == port {
            return Some((i, Reg::Port));
        }
    }
    None
}

impl Cpu {
    /// The `PORTx` bit that would drive `port`'s pin if no timer overrode it.
    pub(crate) fn port_output(&self, port: Port, bit: u8) -> bool {
        let addr = PORTS[port.index()].2;
        self.data[addr as usize] & (1 << bit) != 0
    }

    /// A write through the I/O hooks: `OUT`, `ST`, `STS`, `SBI`, `CBI` and the
    /// read-modify-write instructions all land here.
    pub(crate) fn write_data(&mut self, addr: u16, value: u8, mask: u8) {
        match port_reg(addr) {
            Some((i, Reg::Pin)) => {
                // Writing a 1 to PIN toggles the corresponding PORT bit.
                let port_addr = PORTS[i].2 as usize;
                let port_value = self.data[port_addr] ^ (value & mask);
                self.data[port_addr] = port_value;
                self.refresh_port(i);
            }
            Some((i, Reg::Ddr)) | Some((i, Reg::Port)) => {
                if let Some(slot) = self.data.get_mut(addr as usize) {
                    *slot = value;
                }
                self.refresh_port(i);
            }
            None => {
                if !self.write_timer(addr, value)
                    && !self.write_usart(addr, value)
                    && !self.write_adc(addr, value)
                    && !self.write_spi(addr, value)
                    && !self.write_twi(addr, value)
                    && !self.write_eeprom(addr, value)
                    && !self.write_watchdog(addr, value)
                {
                    if let Some(slot) = self.data.get_mut(addr as usize) {
                        *slot = value;
                    }
                }
            }
        }
    }

    /// Recomputes the PIN register and the three pin states of one port, and
    /// queues an event for every pin whose state changed.
    pub(crate) fn refresh_port(&mut self, i: usize) {
        self.refresh_port_inner(i, true);
    }

    pub(crate) fn refresh_port_quiet(&mut self, i: usize) {
        self.refresh_port_inner(i, false);
    }

    fn refresh_port_inner(&mut self, i: usize, emit: bool) {
        let (pin_addr, ddr_addr, port_addr) = PORTS[i];
        let ddr = self.data[ddr_addr as usize];
        let port_value = self.data[port_addr as usize];
        let input = self.ports[i].input;
        let override_mask = self.ports[i].override_mask;
        let override_value = self.ports[i].override_value;
        let output = (port_value & !override_mask) | (override_value & override_mask);
        let new_pin = (input & !ddr) | (output & ddr);
        if let Some(slot) = self.data.get_mut(pin_addr as usize) {
            *slot = new_pin;
        }

        for bit in 0..8u8 {
            let mask = 1u8 << bit;
            let state = if ddr & mask != 0 {
                if output & mask != 0 {
                    PinState::High
                } else {
                    PinState::Low
                }
            } else if port_value & mask != 0 {
                PinState::InputPullUp
            } else {
                PinState::Input
            };
            let slot = &mut self.ports[i].state[bit as usize];
            if *slot != state {
                *slot = state;
                if emit {
                    self.pending.push((Pin::new(PORT_IDS[i], bit), state));
                }
            }
        }
    }
}
