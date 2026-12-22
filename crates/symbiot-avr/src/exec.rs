use crate::cpu::{Cpu, EIND, RAMPZ, SREG};

fn is_two_word(op: u16) -> bool {
    op & 0xfe0f == 0x9000 /* LDS */
        || op & 0xfe0f == 0x9200 /* STS */
        || op & 0xfe0e == 0x940e /* CALL */
        || op & 0xfe0e == 0x940c /* JMP */
}

impl Cpu {
    /// Runs one step of the core: services a pending interrupt, lets a
    /// sleeping core retire an idle cycle, or executes one instruction. Called
    /// by [`Cpu::run_cycles`].
    pub(crate) fn step(&mut self) {
        if self.sleeping {
            self.step_sleeping();
            return;
        }
        if self.interrupts_enabled()
            && !self.interrupt_delay
            && self.pending_interrupt().is_some()
        {
            self.service_interrupt();
            return;
        }
        let was_enabled = self.interrupts_enabled();
        let before = self.cycles;
        self.execute();
        let delta = self.cycles - before;
        // The instruction after one that sets `I` still runs before a
        // pending interrupt.
        self.interrupt_delay = !was_enabled && self.interrupts_enabled();
        self.advance_timers(delta);
        self.advance_usart_to(self.cycles);
        self.advance_adc_to(self.cycles);
        self.advance_spi_to(self.cycles);
        self.advance_twi_to(self.cycles);
        self.advance_eeprom_to(self.cycles);
        self.advance_watchdog_to(self.cycles);
    }

    /// Retires one idle core cycle while asleep. While an enabled interrupt
    /// is pending, the core pays its wake-up time before vectoring.
    fn step_sleeping(&mut self) {
        if !self.interrupts_enabled() {
            return;
        }
        if self.pending_interrupt().is_some() {
            let delay = self.wake_cycles();
            for _ in 0..delay {
                self.cycles += 1;
                self.advance_sleep(1);
                if !self.sleeping {
                    return;
                }
            }
            self.service_interrupt();
        } else {
            self.cycles += 1;
            self.advance_sleep(1);
        }
    }

    /// Takes the highest-priority pending interrupt, clears its flag and
    /// charges the entry cycles to the timers.
    fn service_interrupt(&mut self) {
        let Some(vector) = self.pending_interrupt() else {
            return;
        };
        self.take_interrupt(vector);
        self.acknowledge_interrupt(vector);
        self.advance_timers(4);
        self.advance_usart_to(self.cycles);
        self.advance_adc_to(self.cycles);
        self.advance_spi_to(self.cycles);
        self.advance_twi_to(self.cycles);
        self.advance_eeprom_to(self.cycles);
        self.advance_watchdog_to(self.cycles);
    }

    /// Pushes the return address, clears `I`, wakes the core and jumps to the
    /// vector's flash address, two words per vector on this part.
    fn take_interrupt(&mut self, vector: u16) {
        let ret = self.pc;
        let sp = self.sp();
        self.set_ram(sp, ret as u8);
        self.set_ram(sp.wrapping_sub(1), (ret >> 8) as u8);
        if self.pc22 {
            self.set_ram(sp.wrapping_sub(2), (ret >> 16) as u8);
        }
        self.set_sp(sp.wrapping_sub(if self.pc22 { 3 } else { 2 }));
        self.data[SREG] &= !0x80;
        self.sleeping = false;
        self.pc = ((vector as u32) * 2) % self.flash.len() as u32;
        self.cycles += 4;
    }

    /// Executes one instruction. Called by [`Cpu::step`].
    ///
    /// This is a branch-for-branch port of the reference executor; the order
    /// of the arms is load-bearing, because several encodings overlap.
    fn execute(&mut self) {
        let opcode = self.flash_word(self.pc);
        // Top-nibble dispatch in front of the reference's if-else chain.
        // Within a bucket the arms stay in reference order, because several
        // encodings overlap and the first match wins. The four LDD/STD arms
        // are duplicated into both 0x8 and 0xa, the two nibbles their mask
        // covers. The 0x9 bucket is large, so bits 15..9 split it again;
        // the one MUL arm that spans two sub-buckets is matched as both.
        match opcode >> 12 {
            0x0 => {
                if opcode & 0xfc00 == 0x0c00 {
                    /* ADD, 0000 11rd dddd rrrr */
                    let d_idx = ((opcode & 0x1f0) >> 4) as usize;
                    let r_idx = ((opcode & 0xf) | ((opcode & 0x200) >> 5)) as usize;
                    let d = self.data[d_idx] as u16;
                    let r = self.data[r_idx] as u16;
                    let sum = d + r;
                    let res = (sum & 255) as u8;
                    self.data[d_idx] = res;
                    let mut s = self.data[SREG] & 0xc0;
                    if res == 0 {
                        s |= 2;
                    }
                    if res & 128 != 0 {
                        s |= 4;
                    }
                    if (res ^ r as u8) & (res ^ d as u8) & 128 != 0 {
                        s |= 8;
                    }
                    if ((s >> 2) & 1) ^ ((s >> 3) & 1) != 0 {
                        s |= 0x10;
                    }
                    if sum & 256 != 0 {
                        s |= 1;
                    }
                    let nr = !res as u16;
                    if ((d & r) | (r & nr) | (nr & d)) & 1 != 0 {
                        s |= 0x20;
                    }
                    self.data[SREG] = s;
                } else if opcode & 0xfc00 == 0x0400 {
                    /* CPC, 0000 01rd dddd rrrr */
                    let arg1 = self.data[((opcode & 0x1f0) >> 4) as usize];
                    let arg2 = self.data[((opcode & 0xf) | ((opcode & 0x200) >> 5)) as usize];
                    let old = self.data[SREG];
                    let carry = old & 1;
                    let res = arg1.wrapping_sub(arg2).wrapping_sub(carry);
                    let mut s = (old & 0xc0)
                        | if res == 0 && (old >> 1) & 1 != 0 { 2 } else { 0 }
                        | if arg2 as u16 + carry as u16 > arg1 as u16 {
                            1
                        } else {
                            0
                        };
                    if res & 128 != 0 {
                        s |= 4;
                    }
                    if (arg1 ^ arg2) & (arg1 ^ res) & 128 != 0 {
                        s |= 8;
                    }
                    if ((s >> 2) & 1) ^ ((s >> 3) & 1) != 0 {
                        s |= 0x10;
                    }
                    if ((!arg1 & arg2) | (arg2 & res) | (res & !arg1)) & 1 != 0 {
                        s |= 0x20;
                    }
                    self.data[SREG] = s;
                } else if opcode & 0xff88 == 0x0308 {
                    /* FMUL, 0000 0011 0ddd 1rrr */
                    let d_idx = ((opcode & 0x70) >> 4) as usize + 16;
                    let r_idx = (opcode & 7) as usize + 16;
                    let v1 = self.data[d_idx] as u32;
                    let v2 = self.data[r_idx] as u32;
                    let p = v1 * v2;
                    let res = ((p << 1) & 0xffff) as u16;
                    self.set_data16(0, res);
                    self.data[SREG] = (self.data[SREG] & 0xfc)
                        | if res == 0 { 2 } else { 0 }
                        | if p & 0x8000 != 0 { 1 } else { 0 };
                    self.cycles += 1;
                } else if opcode & 0xff88 == 0x0380 {
                    /* FMULS, 0000 0011 1ddd 0rrr */
                    let d_idx = ((opcode & 0x70) >> 4) as usize + 16;
                    let r_idx = (opcode & 7) as usize + 16;
                    let v1 = self.data[d_idx] as i8 as i32;
                    let v2 = self.data[r_idx] as i8 as i32;
                    let p = v1 * v2;
                    let res = (p << 1) as u16;
                    self.set_data16(0, res);
                    self.data[SREG] = (self.data[SREG] & 0xfc)
                        | if res == 0 { 2 } else { 0 }
                        | if (p as u32) & 0x8000 != 0 { 1 } else { 0 };
                    self.cycles += 1;
                } else if opcode & 0xff88 == 0x0388 {
                    /* FMULSU, 0000 0011 1ddd 1rrr */
                    let d_idx = ((opcode & 0x70) >> 4) as usize + 16;
                    let r_idx = (opcode & 7) as usize + 16;
                    let v1 = self.data[d_idx] as i8 as i32;
                    let v2 = self.data[r_idx] as i32;
                    let p = v1 * v2;
                    let res = (p << 1) as u16;
                    self.set_data16(0, res);
                    // The reference sets Z when the result is non-zero here; kept
                    // because the oracle is the reference. See the guide's traps.
                    self.data[SREG] = (self.data[SREG] & 0xfc)
                        | if res != 0 { 2 } else { 0 }
                        | if (p as u32) & 0x8000 != 0 { 1 } else { 0 };
                    self.cycles += 1;
                } else if opcode & 0xff00 == 0x0100 {
                    /* MOVW, 0000 0001 dddd rrrr */
                    let r2 = 2 * (opcode & 0xf) as usize;
                    let d2 = 2 * ((opcode & 0xf0) >> 4) as usize;
                    self.data[d2] = self.data[r2];
                    self.data[d2 + 1] = self.data[r2 + 1];
                } else if opcode & 0xff00 == 0x0200 {
                    /* MULS, 0000 0010 dddd rrrr */
                    let d = self.data[((opcode & 0xf0) >> 4) as usize + 16] as i8 as i16;
                    let r = self.data[(opcode & 0xf) as usize + 16] as i8 as i16;
                    let res = (d * r) as u16;
                    self.set_data16(0, res);
                    self.data[SREG] = (self.data[SREG] & 0xfc)
                        | if res == 0 { 2 } else { 0 }
                        | if res & 0x8000 != 0 { 1 } else { 0 };
                    self.cycles += 1;
                } else if opcode & 0xff88 == 0x0300 {
                    /* MULSU, 0000 0011 0ddd 0rrr */
                    let d = self.data[((opcode & 0x70) >> 4) as usize + 16] as i8 as i16;
                    let r = self.data[(opcode & 7) as usize + 16] as i16;
                    let res = (d * r) as u16;
                    self.set_data16(0, res);
                    self.data[SREG] = (self.data[SREG] & 0xfc)
                        | if res == 0 { 2 } else { 0 }
                        | if res & 0x8000 != 0 { 1 } else { 0 };
                    self.cycles += 1;
                } else if opcode == 0 {
                    /* NOP, 0000 0000 0000 0000 */
                } else if opcode & 0xfc00 == 0x0800 {
                    /* SBC, 0000 10rd dddd rrrr */
                    let val1 = self.data[((opcode & 0x1f0) >> 4) as usize];
                    let val2 = self.data[((opcode & 0xf) | ((opcode & 0x200) >> 5)) as usize];
                    let old = self.data[SREG];
                    let carry = old & 1;
                    let res = val1.wrapping_sub(val2).wrapping_sub(carry);
                    self.data[((opcode & 0x1f0) >> 4) as usize] = res;
                    let mut s = (old & 0xc0)
                        | if res == 0 && (old >> 1) & 1 != 0 { 2 } else { 0 }
                        | if val2 as u16 + carry as u16 > val1 as u16 {
                            1
                        } else {
                            0
                        };
                    if res & 128 != 0 {
                        s |= 4;
                    }
                    if (val1 ^ val2) & (val1 ^ res) & 128 != 0 {
                        s |= 8;
                    }
                    if ((s >> 2) & 1) ^ ((s >> 3) & 1) != 0 {
                        s |= 0x10;
                    }
                    if ((!val1 & val2) | (val2 & res) | (res & !val1)) & 1 != 0 {
                        s |= 0x20;
                    }
                    self.data[SREG] = s;
                }
            }
            0x1 => {
                if opcode & 0xfc00 == 0x1c00 {
                    /* ADC, 0001 11rd dddd rrrr */
                    let d_idx = ((opcode & 0x1f0) >> 4) as usize;
                    let r_idx = ((opcode & 0xf) | ((opcode & 0x200) >> 5)) as usize;
                    let d = self.data[d_idx] as u16;
                    let r = self.data[r_idx] as u16;
                    let sum = d + r + (self.data[SREG] & 1) as u16;
                    let res = (sum & 255) as u8;
                    self.data[d_idx] = res;
                    let mut s = self.data[SREG] & 0xc0;
                    if res == 0 {
                        s |= 2;
                    }
                    if res & 128 != 0 {
                        s |= 4;
                    }
                    if (res ^ r as u8) & (d as u8 ^ res) & 128 != 0 {
                        s |= 8;
                    }
                    if ((s >> 2) & 1) ^ ((s >> 3) & 1) != 0 {
                        s |= 0x10;
                    }
                    if sum & 256 != 0 {
                        s |= 1;
                    }
                    let nr = !res as u16;
                    if ((d & r) | (r & nr) | (nr & d)) & 1 != 0 {
                        s |= 0x20;
                    }
                    self.data[SREG] = s;
                } else if opcode & 0xfc00 == 0x1400 {
                    /* CP, 0001 01rd dddd rrrr */
                    let val1 = self.data[((opcode & 0x1f0) >> 4) as usize];
                    let val2 = self.data[((opcode & 0xf) | ((opcode & 0x200) >> 5)) as usize];
                    let res = val1.wrapping_sub(val2);
                    let mut s = self.data[SREG] & 0xc0;
                    if res == 0 {
                        s |= 2;
                    }
                    if res & 128 != 0 {
                        s |= 4;
                    }
                    if (val1 ^ val2) & (val1 ^ res) & 128 != 0 {
                        s |= 8;
                    }
                    if ((s >> 2) & 1) ^ ((s >> 3) & 1) != 0 {
                        s |= 0x10;
                    }
                    if val2 > val1 {
                        s |= 1;
                    }
                    if ((!val1 & val2) | (val2 & res) | (res & !val1)) & 1 != 0 {
                        s |= 0x20;
                    }
                    self.data[SREG] = s;
                } else if opcode & 0xfc00 == 0x1000 {
                    /* CPSE, 0001 00rd dddd rrrr */
                    let d = self.data[((opcode & 0x1f0) >> 4) as usize];
                    let r = self.data[((opcode & 0xf) | ((opcode & 0x200) >> 5)) as usize];
                    if d == r {
                        self.skip_next();
                    }
                } else if opcode & 0xfc00 == 0x1800 {
                    /* SUB, 0001 10rd dddd rrrr */
                    let val1 = self.data[((opcode & 0x1f0) >> 4) as usize];
                    let val2 = self.data[((opcode & 0xf) | ((opcode & 0x200) >> 5)) as usize];
                    let res = val1.wrapping_sub(val2);
                    self.data[((opcode & 0x1f0) >> 4) as usize] = res;
                    let mut s = self.data[SREG] & 0xc0;
                    if res == 0 {
                        s |= 2;
                    }
                    if res & 128 != 0 {
                        s |= 4;
                    }
                    if (val1 ^ val2) & (val1 ^ res) & 128 != 0 {
                        s |= 8;
                    }
                    if ((s >> 2) & 1) ^ ((s >> 3) & 1) != 0 {
                        s |= 0x10;
                    }
                    if val2 > val1 {
                        s |= 1;
                    }
                    if ((!val1 & val2) | (val2 & res) | (res & !val1)) & 1 != 0 {
                        s |= 0x20;
                    }
                    self.data[SREG] = s;
                }
            }
            0x2 => {
                if opcode & 0xfc00 == 0x2000 {
                    /* AND, 0010 00rd dddd rrrr */
                    let d_idx = ((opcode & 0x1f0) >> 4) as usize;
                    let r_idx = ((opcode & 0xf) | ((opcode & 0x200) >> 5)) as usize;
                    let res = self.data[d_idx] & self.data[r_idx];
                    self.data[d_idx] = res;
                    self.set_zns(res);
                } else if opcode & 0xfc00 == 0x2400 {
                    /* EOR, 0010 01rd dddd rrrr */
                    let d_idx = ((opcode & 0x1f0) >> 4) as usize;
                    let r_idx = ((opcode & 0xf) | ((opcode & 0x200) >> 5)) as usize;
                    let res = self.data[d_idx] ^ self.data[r_idx];
                    self.data[d_idx] = res;
                    self.set_zns(res);
                } else if opcode & 0xfc00 == 0x2c00 {
                    /* MOV, 0010 11rd dddd rrrr */
                    let d_idx = ((opcode & 0x1f0) >> 4) as usize;
                    let r_idx = ((opcode & 0xf) | ((opcode & 0x200) >> 5)) as usize;
                    self.data[d_idx] = self.data[r_idx];
                } else if opcode & 0xfc00 == 0x2800 {
                    /* OR, 0010 10rd dddd rrrr */
                    let d_idx = ((opcode & 0x1f0) >> 4) as usize;
                    let r_idx = ((opcode & 0xf) | ((opcode & 0x200) >> 5)) as usize;
                    let res = self.data[d_idx] | self.data[r_idx];
                    self.data[d_idx] = res;
                    self.set_zns(res);
                }
            }
            0x3 => {
                if opcode & 0xf000 == 0x3000 {
                    /* CPI, 0011 KKKK dddd KKKK */
                    let arg1 = self.data[((opcode & 0xf0) >> 4) as usize + 16];
                    let arg2 = ((opcode & 0xf) | ((opcode & 0xf00) >> 4)) as u8;
                    let res = arg1.wrapping_sub(arg2);
                    let mut s = self.data[SREG] & 0xc0;
                    if res == 0 {
                        s |= 2;
                    }
                    if res & 128 != 0 {
                        s |= 4;
                    }
                    if (arg1 ^ arg2) & (arg1 ^ res) & 128 != 0 {
                        s |= 8;
                    }
                    if ((s >> 2) & 1) ^ ((s >> 3) & 1) != 0 {
                        s |= 0x10;
                    }
                    if arg2 > arg1 {
                        s |= 1;
                    }
                    if ((!arg1 & arg2) | (arg2 & res) | (res & !arg1)) & 1 != 0 {
                        s |= 0x20;
                    }
                    self.data[SREG] = s;
                }
            }
            0x4 => {
                if opcode & 0xf000 == 0x4000 {
                    /* SBCI, 0100 KKKK dddd KKKK */
                    let d_idx = ((opcode & 0xf0) >> 4) as usize + 16;
                    let val1 = self.data[d_idx];
                    let val2 = ((opcode & 0xf) | ((opcode & 0xf00) >> 4)) as u8;
                    let old = self.data[SREG];
                    let carry = old & 1;
                    let res = val1.wrapping_sub(val2).wrapping_sub(carry);
                    self.data[d_idx] = res;
                    let mut s = (old & 0xc0)
                        | if res == 0 && (old >> 1) & 1 != 0 { 2 } else { 0 }
                        | if val2 as u16 + carry as u16 > val1 as u16 {
                            1
                        } else {
                            0
                        };
                    if res & 128 != 0 {
                        s |= 4;
                    }
                    if (val1 ^ val2) & (val1 ^ res) & 128 != 0 {
                        s |= 8;
                    }
                    if ((s >> 2) & 1) ^ ((s >> 3) & 1) != 0 {
                        s |= 0x10;
                    }
                    if ((!val1 & val2) | (val2 & res) | (res & !val1)) & 1 != 0 {
                        s |= 0x20;
                    }
                    self.data[SREG] = s;
                }
            }
            0x5 => {
                if opcode & 0xf000 == 0x5000 {
                    /* SUBI, 0101 KKKK dddd KKKK */
                    let d_idx = ((opcode & 0xf0) >> 4) as usize + 16;
                    let val1 = self.data[d_idx];
                    let val2 = ((opcode & 0xf) | ((opcode & 0xf00) >> 4)) as u8;
                    let res = val1.wrapping_sub(val2);
                    self.data[d_idx] = res;
                    let mut s = self.data[SREG] & 0xc0;
                    if res == 0 {
                        s |= 2;
                    }
                    if res & 128 != 0 {
                        s |= 4;
                    }
                    if (val1 ^ val2) & (val1 ^ res) & 128 != 0 {
                        s |= 8;
                    }
                    if ((s >> 2) & 1) ^ ((s >> 3) & 1) != 0 {
                        s |= 0x10;
                    }
                    if val2 > val1 {
                        s |= 1;
                    }
                    if ((!val1 & val2) | (val2 & res) | (res & !val1)) & 1 != 0 {
                        s |= 0x20;
                    }
                    self.data[SREG] = s;
                }
            }
            0x6 => {
                if opcode & 0xf000 == 0x6000 {
                    /* SBR (ORI), 0110 KKKK dddd KKKK */
                    let d_idx = ((opcode & 0xf0) >> 4) as usize + 16;
                    let k = ((opcode & 0xf) | ((opcode & 0xf00) >> 4)) as u8;
                    let res = self.data[d_idx] | k;
                    self.data[d_idx] = res;
                    self.set_zns(res);
                }
            }
            0x7 => {
                if opcode & 0xf000 == 0x7000 {
                    /* ANDI, 0111 KKKK dddd KKKK */
                    let d_idx = ((opcode & 0xf0) >> 4) as usize + 16;
                    let k = ((opcode & 0xf) | ((opcode & 0xf00) >> 4)) as u8;
                    let res = self.data[d_idx] & k;
                    self.data[d_idx] = res;
                    self.set_zns(res);
                }
            }
            0x8 => {
                if opcode & 0xfe0f == 0x8008 {
                    /* LDY, 1000 000d dddd 1000 */
                    self.cycles += 1;
                    self.data[((opcode & 0x1f0) >> 4) as usize] = self.read_data(self.data16(28));
                } else if opcode & 0xd208 == 0x8008
                    && (opcode & 7) | ((opcode & 0xc00) >> 7) | ((opcode & 0x2000) >> 8) != 0
                {
                    /* LDDY, 10q0 qq0d dddd 1qqq */
                    let q = (opcode & 7) | ((opcode & 0xc00) >> 7) | ((opcode & 0x2000) >> 8);
                    let addr = self.data16(28) as u32 + q as u32;
                    self.cycles += 1;
                    self.data[((opcode & 0x1f0) >> 4) as usize] = if addr <= 0xffff {
                        self.read_data(addr as u16)
                    } else {
                        0
                    };
                } else if opcode & 0xfe0f == 0x8000 {
                    /* LDZ, 1000 000d dddd 0000 */
                    self.cycles += 1;
                    self.data[((opcode & 0x1f0) >> 4) as usize] = self.read_data(self.data16(30));
                } else if opcode & 0xd208 == 0x8000
                    && (opcode & 7) | ((opcode & 0xc00) >> 7) | ((opcode & 0x2000) >> 8) != 0
                {
                    /* LDDZ, 10q0 qq0d dddd 0qqq */
                    let q = (opcode & 7) | ((opcode & 0xc00) >> 7) | ((opcode & 0x2000) >> 8);
                    let addr = self.data16(30) as u32 + q as u32;
                    self.cycles += 1;
                    self.data[((opcode & 0x1f0) >> 4) as usize] = if addr <= 0xffff {
                        self.read_data(addr as u16)
                    } else {
                        0
                    };
                } else if opcode & 0xfe0f == 0x8208 {
                    /* STY, 1000 001r rrrr 1000 */
                    let value = self.data[((opcode & 0x1f0) >> 4) as usize];
                    self.write_data(self.data16(28), value, 0xff);
                    self.cycles += 1;
                } else if opcode & 0xd208 == 0x8208
                    && (opcode & 7) | ((opcode & 0xc00) >> 7) | ((opcode & 0x2000) >> 8) != 0
                {
                    /* STDY, 10q0 qq1r rrrr 1qqq */
                    let q = (opcode & 7) | ((opcode & 0xc00) >> 7) | ((opcode & 0x2000) >> 8);
                    let value = self.data[((opcode & 0x1f0) >> 4) as usize];
                    let addr = self.data16(28) as u32 + q as u32;
                    if addr <= 0xffff {
                        self.write_data(addr as u16, value, 0xff);
                    }
                    self.cycles += 1;
                } else if opcode & 0xfe0f == 0x8200 {
                    /* STZ, 1000 001r rrrr 0000 */
                    let value = self.data[((opcode & 0x1f0) >> 4) as usize];
                    self.write_data(self.data16(30), value, 0xff);
                    self.cycles += 1;
                } else if opcode & 0xd208 == 0x8200
                    && (opcode & 7) | ((opcode & 0xc00) >> 7) | ((opcode & 0x2000) >> 8) != 0
                {
                    /* STDZ, 10q0 qq1r rrrr 0qqq */
                    let q = (opcode & 7) | ((opcode & 0xc00) >> 7) | ((opcode & 0x2000) >> 8);
                    let value = self.data[((opcode & 0x1f0) >> 4) as usize];
                    let addr = self.data16(30) as u32 + q as u32;
                    if addr <= 0xffff {
                        self.write_data(addr as u16, value, 0xff);
                    }
                    self.cycles += 1;
                }
            }
            0x9 => {
                match opcode >> 9 {
                    0x48 => {
                        if opcode & 0xfe0f == 0x9006 {
                            /* ELPM(REG), 1001 000d dddd 0110 */
                            let d_idx = ((opcode & 0x1f0) >> 4) as usize;
                            let rampz = self.data[RAMPZ] as u32;
                            self.data[d_idx] = self.flash_byte((rampz << 16) | self.data16(30) as u32);
                            self.cycles += 2;
                        } else if opcode & 0xfe0f == 0x9007 {
                            /* ELPM(INC), 1001 000d dddd 0111 */
                            let d_idx = ((opcode & 0x1f0) >> 4) as usize;
                            let rampz = self.data[RAMPZ];
                            let i = self.data16(30);
                            self.data[d_idx] = self.flash_byte(((rampz as u32) << 16) | i as u32);
                            self.set_data16(30, i.wrapping_add(1));
                            if i == 0xffff {
                                let pages = (self.flash.len() * 2) >> 16;
                                self.data[RAMPZ] = if pages == 0 {
                                    0
                                } else {
                                    ((rampz as usize + 1) % pages) as u8
                                };
                            }
                            self.cycles += 2;
                        } else if opcode & 0xfe0f == 0x9000 {
                            /* LDS, 1001 000d dddd 0000 kkkk kkkk kkkk kkkk */
                            self.cycles += 1;
                            let value = self.read_data(self.flash_word(self.pc.wrapping_add(1)));
                            self.data[((opcode & 0x1f0) >> 4) as usize] = value;
                            self.pc = self.pc.wrapping_add(1);
                        } else if opcode & 0xfe0f == 0x900c {
                            /* LDX, 1001 000d dddd 1100 */
                            self.cycles += 1;
                            self.data[((opcode & 0x1f0) >> 4) as usize] = self.read_data(self.data16(26));
                        } else if opcode & 0xfe0f == 0x900d {
                            /* LDX(INC), 1001 000d dddd 1101 */
                            let x = self.data16(26);
                            self.cycles += 1;
                            self.data[((opcode & 0x1f0) >> 4) as usize] = self.read_data(x);
                            self.set_data16(26, x.wrapping_add(1));
                        } else if opcode & 0xfe0f == 0x900e {
                            /* LDX(DEC), 1001 000d dddd 1110 */
                            let x = self.data16(26).wrapping_sub(1);
                            self.set_data16(26, x);
                            self.cycles += 1;
                            self.data[((opcode & 0x1f0) >> 4) as usize] = self.read_data(x);
                        } else if opcode & 0xfe0f == 0x9009 {
                            /* LDY(INC), 1001 000d dddd 1001 */
                            let y = self.data16(28);
                            self.cycles += 1;
                            self.data[((opcode & 0x1f0) >> 4) as usize] = self.read_data(y);
                            self.set_data16(28, y.wrapping_add(1));
                        } else if opcode & 0xfe0f == 0x900a {
                            /* LDY(DEC), 1001 000d dddd 1010 */
                            let y = self.data16(28).wrapping_sub(1);
                            self.set_data16(28, y);
                            self.cycles += 1;
                            self.data[((opcode & 0x1f0) >> 4) as usize] = self.read_data(y);
                        } else if opcode & 0xfe0f == 0x9001 {
                            /* LDZ(INC), 1001 000d dddd 0001 */
                            let z = self.data16(30);
                            self.cycles += 1;
                            self.data[((opcode & 0x1f0) >> 4) as usize] = self.read_data(z);
                            self.set_data16(30, z.wrapping_add(1));
                        } else if opcode & 0xfe0f == 0x9002 {
                            /* LDZ(DEC), 1001 000d dddd 0010 */
                            let z = self.data16(30).wrapping_sub(1);
                            self.set_data16(30, z);
                            self.cycles += 1;
                            self.data[((opcode & 0x1f0) >> 4) as usize] = self.read_data(z);
                        } else if opcode & 0xfe0f == 0x9004 {
                            /* LPM(REG), 1001 000d dddd 0100 */
                            self.data[((opcode & 0x1f0) >> 4) as usize] =
                                self.flash_byte(self.data16(30) as u32);
                            self.cycles += 2;
                        } else if opcode & 0xfe0f == 0x9005 {
                            /* LPM(INC), 1001 000d dddd 0101 */
                            let i = self.data16(30);
                            self.data[((opcode & 0x1f0) >> 4) as usize] = self.flash_byte(i as u32);
                            self.set_data16(30, i.wrapping_add(1));
                            self.cycles += 2;
                        } else if opcode & 0xfe0f == 0x900f {
                            /* POP, 1001 000d dddd 1111 */
                            let sp = self.sp().wrapping_add(1);
                            self.set_sp(sp);
                            self.data[((opcode & 0x1f0) >> 4) as usize] = self.read_data(sp);
                            self.cycles += 1;
                        }
                    }
                    0x49 => {
                        if opcode & 0xfe0f == 0x9206 {
                            /* LAC, 1001 001r rrrr 0110 */
                            let r_idx = ((opcode & 0x1f0) >> 4) as usize;
                            let clear = self.data[r_idx];
                            let z = self.data16(30);
                            let value = self.read_data(z);
                            self.write_data(z, value & (255 - clear), 0xff);
                            self.data[r_idx] = value;
                        } else if opcode & 0xfe0f == 0x9205 {
                            /* LAS, 1001 001r rrrr 0101 */
                            let r_idx = ((opcode & 0x1f0) >> 4) as usize;
                            let set = self.data[r_idx];
                            let z = self.data16(30);
                            let value = self.read_data(z);
                            self.write_data(z, value | set, 0xff);
                            self.data[r_idx] = value;
                        } else if opcode & 0xfe0f == 0x9207 {
                            /* LAT, 1001 001r rrrr 0111 */
                            let r_idx = ((opcode & 0x1f0) >> 4) as usize;
                            let reg = self.data[r_idx];
                            let z = self.data16(30);
                            let value = self.read_data(z);
                            self.write_data(z, reg ^ value, 0xff);
                            self.data[r_idx] = value;
                        } else if opcode & 0xfe0f == 0x920f {
                            /* PUSH, 1001 001d dddd 1111 */
                            let sp = self.sp();
                            let value = self.data[((opcode & 0x1f0) >> 4) as usize];
                            self.set_ram(sp, value);
                            self.set_sp(sp.wrapping_sub(1));
                            self.cycles += 1;
                        } else if opcode & 0xfe0f == 0x9200 {
                            /* STS, 1001 001d dddd 0000 kkkk kkkk kkkk kkkk */
                            let value = self.data[((opcode & 0x1f0) >> 4) as usize];
                            let addr = self.flash_word(self.pc.wrapping_add(1));
                            self.write_data(addr, value, 0xff);
                            self.pc = self.pc.wrapping_add(1);
                            self.cycles += 1;
                        } else if opcode & 0xfe0f == 0x920c {
                            /* STX, 1001 001r rrrr 1100 */
                            let value = self.data[((opcode & 0x1f0) >> 4) as usize];
                            self.write_data(self.data16(26), value, 0xff);
                            self.cycles += 1;
                        } else if opcode & 0xfe0f == 0x920d {
                            /* STX(INC), 1001 001r rrrr 1101 */
                            let x = self.data16(26);
                            let value = self.data[((opcode & 0x1f0) >> 4) as usize];
                            self.write_data(x, value, 0xff);
                            self.set_data16(26, x.wrapping_add(1));
                            self.cycles += 1;
                        } else if opcode & 0xfe0f == 0x920e {
                            /* STX(DEC), 1001 001r rrrr 1110 */
                            let value = self.data[((opcode & 0x1f0) >> 4) as usize];
                            let x = self.data16(26).wrapping_sub(1);
                            self.set_data16(26, x);
                            self.write_data(x, value, 0xff);
                            self.cycles += 1;
                        } else if opcode & 0xfe0f == 0x9209 {
                            /* STY(INC), 1001 001r rrrr 1001 */
                            let value = self.data[((opcode & 0x1f0) >> 4) as usize];
                            let y = self.data16(28);
                            self.write_data(y, value, 0xff);
                            self.set_data16(28, y.wrapping_add(1));
                            self.cycles += 1;
                        } else if opcode & 0xfe0f == 0x920a {
                            /* STY(DEC), 1001 001r rrrr 1010 */
                            let value = self.data[((opcode & 0x1f0) >> 4) as usize];
                            let y = self.data16(28).wrapping_sub(1);
                            self.set_data16(28, y);
                            self.write_data(y, value, 0xff);
                            self.cycles += 1;
                        } else if opcode & 0xfe0f == 0x9201 {
                            /* STZ(INC), 1001 001r rrrr 0001 */
                            let value = self.data[((opcode & 0x1f0) >> 4) as usize];
                            let z = self.data16(30);
                            self.write_data(z, value, 0xff);
                            self.set_data16(30, z.wrapping_add(1));
                            self.cycles += 1;
                        } else if opcode & 0xfe0f == 0x9202 {
                            /* STZ(DEC), 1001 001r rrrr 0010 */
                            let value = self.data[((opcode & 0x1f0) >> 4) as usize];
                            let z = self.data16(30).wrapping_sub(1);
                            self.set_data16(30, z);
                            self.write_data(z, value, 0xff);
                            self.cycles += 1;
                        } else if opcode & 0xfe0f == 0x9204 {
                            /* XCH, 1001 001r rrrr 0100 */
                            let r_idx = ((opcode & 0x1f0) >> 4) as usize;
                            let val1 = self.data[r_idx];
                            let z = self.data16(30);
                            let val2 = self.read_data(z);
                            self.set_ram(z, val1);
                            self.data[r_idx] = val2;
                        }
                    }
                    0x4a => {
                        if opcode & 0xfe0f == 0x9405 {
                            /* ASR, 1001 010d dddd 0101 */
                            let d_idx = ((opcode & 0x1f0) >> 4) as usize;
                            let value = self.data[d_idx];
                            let res = (value >> 1) | (value & 128);
                            self.data[d_idx] = res;
                            let mut s = self.data[SREG] & 0xe0;
                            if res == 0 {
                                s |= 2;
                            }
                            if res & 128 != 0 {
                                s |= 4;
                            }
                            if value & 1 != 0 {
                                s |= 1;
                            }
                            if ((s >> 2) & 1) ^ (s & 1) != 0 {
                                s |= 8;
                            }
                            if ((s >> 2) & 1) ^ ((s >> 3) & 1) != 0 {
                                s |= 0x10;
                            }
                            self.data[SREG] = s;
                        } else if opcode & 0xff8f == 0x9488 {
                            /* BCLR, 1001 0100 1sss 1000 */
                            self.data[SREG] &= !(1u8 << ((opcode & 0x70) >> 4));
                        } else if opcode & 0xff8f == 0x9408 {
                            /* BSET, 1001 0100 0sss 1000 */
                            self.data[SREG] |= 1u8 << ((opcode & 0x70) >> 4);
                        } else if opcode & 0xfe0e == 0x940e {
                            /* CALL, 1001 010k kkkk 111k kkkk kkkk kkkk kkkk */
                            let k = self.flash_word(self.pc.wrapping_add(1)) as u32
                                | (((opcode & 1) as u32) << 16)
                                | (((opcode & 0x1f0) as u32) << 13);
                            let ret = self.pc.wrapping_add(2);
                            let sp = self.sp();
                            self.set_ram(sp, ret as u8);
                            self.set_ram(sp.wrapping_sub(1), (ret >> 8) as u8);
                            if self.pc22 {
                                self.set_ram(sp.wrapping_sub(2), (ret >> 16) as u8);
                            }
                            self.set_sp(sp.wrapping_sub(if self.pc22 { 3 } else { 2 }));
                            self.pc = k.wrapping_sub(1);
                            self.cycles += if self.pc22 { 4 } else { 3 };
                        } else if opcode & 0xfe0f == 0x9400 {
                            /* COM, 1001 010d dddd 0000 */
                            let d_idx = ((opcode & 0x1f0) >> 4) as usize;
                            let res = 255 - self.data[d_idx];
                            self.data[d_idx] = res;
                            self.data[SREG] |= 1;
                            self.set_zns(res);
                        } else if opcode & 0xfe0f == 0x940a {
                            /* DEC, 1001 010d dddd 1010 */
                            let d_idx = ((opcode & 0x1f0) >> 4) as usize;
                            let value = self.data[d_idx];
                            let res = value.wrapping_sub(1);
                            self.data[d_idx] = res;
                            let mut s = self.data[SREG] & 0xe1;
                            if res == 0 {
                                s |= 2;
                            }
                            if res & 128 != 0 {
                                s |= 4;
                            }
                            if value == 128 {
                                s |= 8;
                            }
                            if ((s >> 2) & 1) ^ ((s >> 3) & 1) != 0 {
                                s |= 0x10;
                            }
                            self.data[SREG] = s;
                        } else if opcode == 0x9519 {
                            /* EICALL, 1001 0101 0001 1001 */
                            let ret = self.pc.wrapping_add(1);
                            let sp = self.sp();
                            let eind = self.data[EIND] as u32;
                            self.set_ram(sp, ret as u8);
                            self.set_ram(sp.wrapping_sub(1), (ret >> 8) as u8);
                            self.set_ram(sp.wrapping_sub(2), (ret >> 16) as u8);
                            self.set_sp(sp.wrapping_sub(3));
                            self.pc = ((eind << 16) | self.data16(30) as u32).wrapping_sub(1);
                            self.cycles += 3;
                        } else if opcode == 0x9419 {
                            /* EIJMP, 1001 0100 0001 1001 */
                            let eind = self.data[EIND] as u32;
                            self.pc = ((eind << 16) | self.data16(30) as u32).wrapping_sub(1);
                            self.cycles += 1;
                        } else if opcode == 0x95d8 {
                            /* ELPM, 1001 0101 1101 1000 */
                            let rampz = self.data[RAMPZ] as u32;
                            self.data[0] = self.flash_byte((rampz << 16) | self.data16(30) as u32);
                            self.cycles += 2;
                        } else if opcode == 0x9509 {
                            /* ICALL, 1001 0101 0000 1001 */
                            let ret = self.pc.wrapping_add(1);
                            let sp = self.sp();
                            self.set_ram(sp, ret as u8);
                            self.set_ram(sp.wrapping_sub(1), (ret >> 8) as u8);
                            if self.pc22 {
                                self.set_ram(sp.wrapping_sub(2), (ret >> 16) as u8);
                            }
                            self.set_sp(sp.wrapping_sub(if self.pc22 { 3 } else { 2 }));
                            self.pc = (self.data16(30) as u32).wrapping_sub(1);
                            self.cycles += if self.pc22 { 3 } else { 2 };
                        } else if opcode == 0x9409 {
                            /* IJMP, 1001 0100 0000 1001 */
                            self.pc = (self.data16(30) as u32).wrapping_sub(1);
                            self.cycles += 1;
                        } else if opcode & 0xfe0f == 0x9403 {
                            /* INC, 1001 010d dddd 0011 */
                            let d_idx = ((opcode & 0x1f0) >> 4) as usize;
                            let d = self.data[d_idx];
                            let res = d.wrapping_add(1);
                            self.data[d_idx] = res;
                            let mut s = self.data[SREG] & 0xe1;
                            if res == 0 {
                                s |= 2;
                            }
                            if res & 128 != 0 {
                                s |= 4;
                            }
                            if d == 127 {
                                s |= 8;
                            }
                            if ((s >> 2) & 1) ^ ((s >> 3) & 1) != 0 {
                                s |= 0x10;
                            }
                            self.data[SREG] = s;
                        } else if opcode & 0xfe0e == 0x940c {
                            /* JMP, 1001 010k kkkk 110k kkkk kkkk kkkk kkkk */
                            let k = self.flash_word(self.pc.wrapping_add(1)) as u32
                                | (((opcode & 1) as u32) << 16)
                                | (((opcode & 0x1f0) as u32) << 13);
                            self.pc = k.wrapping_sub(1);
                            self.cycles += 2;
                        } else if opcode == 0x95c8 {
                            /* LPM, 1001 0101 1100 1000 */
                            self.data[0] = self.flash_byte(self.data16(30) as u32);
                            self.cycles += 2;
                        } else if opcode & 0xfe0f == 0x9406 {
                            /* LSR, 1001 010d dddd 0110 */
                            let d_idx = ((opcode & 0x1f0) >> 4) as usize;
                            let value = self.data[d_idx];
                            let res = value >> 1;
                            self.data[d_idx] = res;
                            let mut s = self.data[SREG] & 0xe0;
                            if res == 0 {
                                s |= 2;
                            }
                            if res & 128 != 0 {
                                s |= 4;
                            }
                            if value & 1 != 0 {
                                s |= 1;
                            }
                            if ((s >> 2) & 1) ^ (s & 1) != 0 {
                                s |= 8;
                            }
                            if ((s >> 2) & 1) ^ ((s >> 3) & 1) != 0 {
                                s |= 0x10;
                            }
                            self.data[SREG] = s;
                        } else if opcode & 0xfe0f == 0x9401 {
                            /* NEG, 1001 010d dddd 0001 */
                            let d_idx = ((opcode & 0x1f0) >> 4) as usize;
                            let value = self.data[d_idx];
                            let res = 0u8.wrapping_sub(value);
                            self.data[d_idx] = res;
                            let mut s = self.data[SREG] & 0xc0;
                            if res == 0 {
                                s |= 2;
                            }
                            if res & 128 != 0 {
                                s |= 4;
                            }
                            // Reference quirk: it tests `128 === R` with R a signed JS number
                            // in [-255, 0], which is never true, so NEG never sets V.
                            if ((s >> 2) & 1) ^ ((s >> 3) & 1) != 0 {
                                s |= 0x10;
                            }
                            if res != 0 {
                                s |= 1;
                            }
                            if ((res | value) & 1) != 0 {
                                s |= 0x20;
                            }
                            self.data[SREG] = s;
                        } else if opcode == 0x9508 {
                            /* RET, 1001 0101 0000 1000 */
                            let n = if self.pc22 { 3 } else { 2 };
                            let i = self.sp().wrapping_add(n);
                            self.set_sp(i);
                            let lo = self.read_data(i) as u32;
                            let hi = self.read_data(i.wrapping_sub(1)) as u32;
                            let top = if self.pc22 {
                                self.read_data(i.wrapping_sub(2)) as u32
                            } else {
                                0
                            };
                            self.pc = ((top << 16) | (hi << 8) | lo).wrapping_sub(1);
                            self.cycles += if self.pc22 { 4 } else { 3 };
                        } else if opcode == 0x9518 {
                            /* RETI, 1001 0101 0001 1000 */
                            let n = if self.pc22 { 3 } else { 2 };
                            let i = self.sp().wrapping_add(n);
                            self.set_sp(i);
                            let lo = self.read_data(i) as u32;
                            let hi = self.read_data(i.wrapping_sub(1)) as u32;
                            let top = if self.pc22 {
                                self.read_data(i.wrapping_sub(2)) as u32
                            } else {
                                0
                            };
                            self.pc = ((top << 16) | (hi << 8) | lo).wrapping_sub(1);
                            self.cycles += if self.pc22 { 4 } else { 3 };
                            self.data[SREG] |= 0x80;
                        } else if opcode & 0xfe0f == 0x9407 {
                            /* ROR, 1001 010d dddd 0111 */
                            let d_idx = ((opcode & 0x1f0) >> 4) as usize;
                            let value = self.data[d_idx];
                            let old = self.data[SREG];
                            let res = (value >> 1) | ((old & 1) << 7);
                            self.data[d_idx] = res;
                            let mut s = old & 0xe0;
                            if res == 0 {
                                s |= 2;
                            }
                            if res & 128 != 0 {
                                s |= 4;
                            }
                            if value & 1 != 0 {
                                s |= 1;
                            }
                            if ((s >> 2) & 1) ^ (s & 1) != 0 {
                                s |= 8;
                            }
                            if ((s >> 2) & 1) ^ ((s >> 3) & 1) != 0 {
                                s |= 0x10;
                            }
                            self.data[SREG] = s;
                        } else if opcode == 0x9588 {
                            /* SLEEP, 1001 0101 1000 1000 */
                            if self.sleep_enabled() {
                                self.sleeping = true;
                            }
                        } else if opcode == 0x95e8 {
                            /* SPM, 1001 0101 1110 1000 */
                            /* not implemented */
                        } else if opcode == 0x95f8 {
                            /* SPM(INC), 1001 0101 1111 1000 */
                            /* not implemented */
                        } else if opcode & 0xfe0f == 0x9402 {
                            /* SWAP, 1001 010d dddd 0010 */
                            let d_idx = ((opcode & 0x1f0) >> 4) as usize;
                            let value = self.data[d_idx];
                            self.data[d_idx] = ((value & 15) << 4) | ((value & 240) >> 4);
                        } else if opcode == 0x95a8 {
                            /* WDR, 1001 0101 1010 1000 */
                            self.wdr = true;
                            let now = self.cycles;
                            self.service_watchdog(now);
                        }
                    }
                    0x4b => {
                        if opcode & 0xff00 == 0x9600 {
                            /* ADIW, 1001 0110 KKdd KKKK */
                            let addr = 2 * ((opcode & 0x30) >> 4) + 24;
                            let value = self.data16(addr);
                            let k = (opcode & 0xf) | ((opcode & 0xc0) >> 2);
                            let res = value.wrapping_add(k);
                            self.set_data16(addr, res);
                            let mut s = self.data[SREG] & 0xe0;
                            if res == 0 {
                                s |= 2;
                            }
                            if res & 0x8000 != 0 {
                                s |= 4;
                            }
                            if !value & res & 0x8000 != 0 {
                                s |= 8;
                            }
                            if ((s >> 2) & 1) ^ ((s >> 3) & 1) != 0 {
                                s |= 0x10;
                            }
                            if !res & value & 0x8000 != 0 {
                                s |= 1;
                            }
                            self.data[SREG] = s;
                            self.cycles += 1;
                        } else if opcode & 0xff00 == 0x9700 {
                            /* SBIW, 1001 0111 KKdd KKKK */
                            let i = 2 * ((opcode & 0x30) >> 4) + 24;
                            let a = self.data16(i);
                            let k = (opcode & 0xf) | ((opcode & 0xc0) >> 2);
                            let res = a.wrapping_sub(k);
                            self.set_data16(i, res);
                            let mut s = self.data[SREG] & 0xc0;
                            if res == 0 {
                                s |= 2;
                            }
                            if res & 0x8000 != 0 {
                                s |= 4;
                            }
                            if a & !res & 0x8000 != 0 {
                                s |= 8;
                            }
                            if ((s >> 2) & 1) ^ ((s >> 3) & 1) != 0 {
                                s |= 0x10;
                            }
                            if k > a {
                                s |= 1;
                            }
                            if ((!a & k) | (k & res) | (res & !a)) & 1 != 0 {
                                s |= 0x20;
                            }
                            self.data[SREG] = s;
                            self.cycles += 1;
                        }
                    }
                    0x4c => {
                        if opcode & 0xff00 == 0x9800 {
                            /* CBI, 1001 1000 AAAA Abbb */
                            let addr = ((opcode & 0xf8) >> 3) + 32;
                            let b = opcode & 7;
                            let value = self.read_data(addr);
                            let mask = 1u8 << b;
                            self.write_data(addr, value & !mask, mask);
                        } else if opcode & 0xff00 == 0x9900 {
                            /* SBIC, 1001 1001 AAAA Abbb */
                            let value = self.read_data(((opcode & 0xf8) >> 3) + 32);
                            if value & (1u8 << (opcode & 7)) == 0 {
                                self.skip_next();
                            }
                        }
                    }
                    0x4d => {
                        if opcode & 0xff00 == 0x9a00 {
                            /* SBI, 1001 1010 AAAA Abbb */
                            let target = ((opcode & 0xf8) >> 3) + 32;
                            let mask = 1u8 << (opcode & 7);
                            let value = self.read_data(target);
                            self.write_data(target, value | mask, mask);
                            self.cycles += 1;
                        } else if opcode & 0xff00 == 0x9b00 {
                            /* SBIS, 1001 1011 AAAA Abbb */
                            let value = self.read_data(((opcode & 0xf8) >> 3) + 32);
                            if value & (1u8 << (opcode & 7)) != 0 {
                                self.skip_next();
                            }
                        }
                    }
                    0x4e | 0x4f => {
                        /* MUL, 1001 11rd dddd rrrr */
                        let d = self.data[((opcode & 0x1f0) >> 4) as usize] as u16;
                        let r = self.data[((opcode & 0xf) | ((opcode & 0x200) >> 5)) as usize] as u16;
                        let res = d * r;
                        self.set_data16(0, res);
                        self.data[SREG] = (self.data[SREG] & 0xfc)
                            | if res == 0 { 2 } else { 0 }
                            | if res & 0x8000 != 0 { 1 } else { 0 };
                        self.cycles += 1;
                    }
                    _ => {}
                }
            }
            0xa => {
                if opcode & 0xd208 == 0x8008
                    && (opcode & 7) | ((opcode & 0xc00) >> 7) | ((opcode & 0x2000) >> 8) != 0
                {
                    /* LDDY, 10q0 qq0d dddd 1qqq */
                    let q = (opcode & 7) | ((opcode & 0xc00) >> 7) | ((opcode & 0x2000) >> 8);
                    let addr = self.data16(28) as u32 + q as u32;
                    self.cycles += 1;
                    self.data[((opcode & 0x1f0) >> 4) as usize] = if addr <= 0xffff {
                        self.read_data(addr as u16)
                    } else {
                        0
                    };
                } else if opcode & 0xd208 == 0x8000
                    && (opcode & 7) | ((opcode & 0xc00) >> 7) | ((opcode & 0x2000) >> 8) != 0
                {
                    /* LDDZ, 10q0 qq0d dddd 0qqq */
                    let q = (opcode & 7) | ((opcode & 0xc00) >> 7) | ((opcode & 0x2000) >> 8);
                    let addr = self.data16(30) as u32 + q as u32;
                    self.cycles += 1;
                    self.data[((opcode & 0x1f0) >> 4) as usize] = if addr <= 0xffff {
                        self.read_data(addr as u16)
                    } else {
                        0
                    };
                } else if opcode & 0xd208 == 0x8208
                    && (opcode & 7) | ((opcode & 0xc00) >> 7) | ((opcode & 0x2000) >> 8) != 0
                {
                    /* STDY, 10q0 qq1r rrrr 1qqq */
                    let q = (opcode & 7) | ((opcode & 0xc00) >> 7) | ((opcode & 0x2000) >> 8);
                    let value = self.data[((opcode & 0x1f0) >> 4) as usize];
                    let addr = self.data16(28) as u32 + q as u32;
                    if addr <= 0xffff {
                        self.write_data(addr as u16, value, 0xff);
                    }
                    self.cycles += 1;
                } else if opcode & 0xd208 == 0x8200
                    && (opcode & 7) | ((opcode & 0xc00) >> 7) | ((opcode & 0x2000) >> 8) != 0
                {
                    /* STDZ, 10q0 qq1r rrrr 0qqq */
                    let q = (opcode & 7) | ((opcode & 0xc00) >> 7) | ((opcode & 0x2000) >> 8);
                    let value = self.data[((opcode & 0x1f0) >> 4) as usize];
                    let addr = self.data16(30) as u32 + q as u32;
                    if addr <= 0xffff {
                        self.write_data(addr as u16, value, 0xff);
                    }
                    self.cycles += 1;
                }
            }
            0xb => {
                if opcode & 0xf800 == 0xb000 {
                    /* IN, 1011 0AAd dddd AAAA */
                    let addr = ((opcode & 0xf) | ((opcode & 0x600) >> 5)) + 32;
                    let d_idx = ((opcode & 0x1f0) >> 4) as usize;
                    self.data[d_idx] = self.read_data(addr);
                } else if opcode & 0xf800 == 0xb800 {
                    /* OUT, 1011 1AAr rrrr AAAA */
                    let addr = ((opcode & 0xf) | ((opcode & 0x600) >> 5)) + 32;
                    let value = self.data[((opcode & 0x1f0) >> 4) as usize];
                    self.write_data(addr, value, 0xff);
                }
            }
            0xc => {
                if opcode & 0xf000 == 0xc000 {
                    /* RJMP, 1100 kkkk kkkk kkkk */
                    let k = (opcode & 0x7ff) as i32 - if opcode & 0x800 != 0 { 0x800 } else { 0 };
                    self.pc = self.pc.wrapping_add(k as u32);
                    self.cycles += 1;
                }
            }
            0xd => {
                if opcode & 0xf000 == 0xd000 {
                    /* RCALL, 1101 kkkk kkkk kkkk */
                    let k = (opcode & 0x7ff) as i32 - if opcode & 0x800 != 0 { 0x800 } else { 0 };
                    let ret = self.pc.wrapping_add(1);
                    let sp = self.sp();
                    self.set_ram(sp, ret as u8);
                    self.set_ram(sp.wrapping_sub(1), (ret >> 8) as u8);
                    if self.pc22 {
                        self.set_ram(sp.wrapping_sub(2), (ret >> 16) as u8);
                    }
                    self.set_sp(sp.wrapping_sub(if self.pc22 { 3 } else { 2 }));
                    self.pc = self.pc.wrapping_add(k as u32);
                    self.cycles += if self.pc22 { 3 } else { 2 };
                }
            }
            0xe => {
                if opcode & 0xf000 == 0xe000 {
                    /* LDI, 1110 KKKK dddd KKKK */
                    let d_idx = ((opcode & 0xf0) >> 4) as usize + 16;
                    let k = ((opcode & 0xf) | ((opcode & 0xf00) >> 4)) as u8;
                    self.data[d_idx] = k;
                }
            }
            0xf => {
                if opcode & 0xfe08 == 0xf800 {
                    /* BLD, 1111 100d dddd 0bbb */
                    let b = opcode & 7;
                    let d_idx = ((opcode & 0x1f0) >> 4) as usize;
                    self.data[d_idx] = (!(1u8 << b) & self.data[d_idx])
                        | (((self.data[SREG] >> 6) & 1) << b);
                } else if opcode & 0xfc00 == 0xf400 {
                    /* BRBC, 1111 01kk kkkk ksss */
                    if self.data[SREG] & (1 << (opcode & 7)) == 0 {
                        let offset = (((opcode & 0x1f8) >> 3) as i32)
                            - if opcode & 0x200 != 0 { 0x40 } else { 0 };
                        self.pc = self.pc.wrapping_add(offset as u32);
                        self.cycles += 1;
                    }
                } else if opcode & 0xfc00 == 0xf000 {
                    /* BRBS, 1111 00kk kkkk ksss */
                    if self.data[SREG] & (1 << (opcode & 7)) != 0 {
                        let offset = (((opcode & 0x1f8) >> 3) as i32)
                            - if opcode & 0x200 != 0 { 0x40 } else { 0 };
                        self.pc = self.pc.wrapping_add(offset as u32);
                        self.cycles += 1;
                    }
                } else if opcode & 0xfe08 == 0xfa00 {
                    /* BST, 1111 101d dddd 0bbb */
                    let d = self.data[((opcode & 0x1f0) >> 4) as usize];
                    let b = opcode & 7;
                    self.data[SREG] =
                        (self.data[SREG] & 0xbf) | if (d >> b) & 1 != 0 { 0x40 } else { 0 };
                } else if opcode & 0xfe08 == 0xfc00 {
                    /* SBRC, 1111 110r rrrr 0bbb */
                    let value = self.data[((opcode & 0x1f0) >> 4) as usize];
                    if value & (1u8 << (opcode & 7)) == 0 {
                        self.skip_next();
                    }
                } else if opcode & 0xfe08 == 0xfe00 {
                    /* SBRS, 1111 111r rrrr 0bbb */
                    let value = self.data[((opcode & 0x1f0) >> 4) as usize];
                    if value & (1u8 << (opcode & 7)) != 0 {
                        self.skip_next();
                    }
                }
            }
            _ => {}
        }

        let next = self.pc.wrapping_add(1);
        let len = self.flash.len() as u32;
        self.pc = if next < len { next } else { next % len };
        self.cycles += 1;
    }

    fn set_zns(&mut self, res: u8) {
        let mut s = self.data[SREG] & 0xe1;
        if res == 0 {
            s |= 2;
        }
        if res & 128 != 0 {
            s |= 4;
        }
        if ((s >> 2) & 1) ^ ((s >> 3) & 1) != 0 {
            s |= 0x10;
        }
        self.data[SREG] = s;
    }

    fn skip_next(&mut self) {
        let next = self.flash_word(self.pc.wrapping_add(1));
        let n = if is_two_word(next) { 2 } else { 1 };
        self.pc = self.pc.wrapping_add(n);
        self.cycles += n as u64;
    }
}
