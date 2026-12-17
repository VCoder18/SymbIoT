//! A small two-pass AVR assembler for tests and examples.
//!
//! One instruction per line, optional `#`/`;` comments, `label:` prefixes,
//! numeric operands in decimal or `0x` hex, and the `_REPLACE`, `_LOC` and
//! `_IW` directives. Labels are byte addresses so `_LOC` and relative jump
//! arithmetic agree. Output is instruction words, ready for `Cpu::new`.

use std::collections::BTreeMap;
use std::fmt;

/// Assembled words and the byte address of each label.
#[derive(Clone, Debug, PartialEq, Eq, Default)]
pub struct Assembly {
    pub words: Vec<u16>,
    pub labels: BTreeMap<String, u32>,
}

/// One source line that could not be assembled.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct AsmError {
    pub line: usize,
    pub message: String,
}

impl fmt::Display for AsmError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "line {}: {}", self.line, self.message)
    }
}

impl std::error::Error for AsmError {}

/// Assembles AVR source into words and labels, or returns every error found.
pub fn assemble(source: &str) -> Result<Assembly, Vec<AsmError>> {
    Program::parse(source).finish()
}

#[derive(Clone, Debug)]
struct Operands {
    first: Option<String>,
    second: Option<String>,
}

#[derive(Clone, Debug)]
struct Instruction {
    line: usize,
    offset: u32,
    mnemonic: String,
    operands: Operands,
}

#[derive(Clone, Debug)]
enum Slot {
    Instruction(Instruction),
    Word { offset: u32, value: u16 },
}

const FIXED: &[(&str, u16)] = &[
    ("BREAK", 0x9598),
    ("CLC", 0x9488),
    ("CLH", 0x94d8),
    ("CLI", 0x94f8),
    ("CLN", 0x94a8),
    ("CLS", 0x94c8),
    ("CLT", 0x94e8),
    ("CLV", 0x94b8),
    ("CLZ", 0x9498),
    ("EICALL", 0x9519),
    ("EIJMP", 0x9419),
    ("ICALL", 0x9509),
    ("IJMP", 0x9409),
    ("NOP", 0x0000),
    ("RET", 0x9508),
    ("RETI", 0x9518),
    ("SEC", 0x9408),
    ("SEH", 0x9458),
    ("SEI", 0x9478),
    ("SEN", 0x9428),
    ("SES", 0x9448),
    ("SET", 0x9468),
    ("SEV", 0x9438),
    ("SEZ", 0x9418),
    ("SLEEP", 0x9588),
    ("WDR", 0x95a8),
];

const BINARY: &[(&str, u16)] = &[
    ("ADD", 0x0c00),
    ("ADC", 0x1c00),
    ("AND", 0x2000),
    ("CP", 0x1400),
    ("CPC", 0x0400),
    ("CPSE", 0x1000),
    ("EOR", 0x2400),
    ("MOV", 0x2c00),
    ("MUL", 0x9c00),
    ("OR", 0x2800),
    ("SBC", 0x0800),
    ("SUB", 0x1800),
];

const IMMEDIATE: &[(&str, u16)] = &[
    ("ANDI", 0x7000),
    ("CPI", 0x3000),
    ("LDI", 0xe000),
    ("ORI", 0x6000),
    ("SBCI", 0x4000),
    ("SBR", 0x6000),
    ("SUBI", 0x5000),
];

const UNARY: &[(&str, u16)] = &[
    ("ASR", 0x9405),
    ("COM", 0x9400),
    ("DEC", 0x940a),
    ("INC", 0x9403),
    ("LSR", 0x9406),
    ("NEG", 0x9401),
    ("POP", 0x900f),
    ("PUSH", 0x920f),
    ("ROR", 0x9407),
    ("SWAP", 0x9402),
];

const BRANCH_ALIASES: &[(&str, u16, u16)] = &[
    ("BRCC", 0xf400, 0),
    ("BRCS", 0xf000, 0),
    ("BREQ", 0xf000, 1),
    ("BRGE", 0xf400, 4),
    ("BRHC", 0xf400, 5),
    ("BRHS", 0xf000, 5),
    ("BRID", 0xf400, 7),
    ("BRIE", 0xf000, 7),
    ("BRLO", 0xf000, 0),
    ("BRLT", 0xf000, 4),
    ("BRMI", 0xf000, 2),
    ("BRNE", 0xf400, 1),
    ("BRPL", 0xf400, 2),
    ("BRSH", 0xf400, 0),
    ("BRTC", 0xf400, 6),
    ("BRTS", 0xf000, 6),
    ("BRVC", 0xf400, 3),
    ("BRVS", 0xf000, 3),
];

#[derive(Default)]
struct Program {
    slots: Vec<Slot>,
    labels: BTreeMap<String, u32>,
    replacements: BTreeMap<String, String>,
    offset: u32,
    errors: Vec<AsmError>,
}

impl Program {
    fn parse(source: &str) -> Self {
        let mut program = Self::default();
        for (index, raw) in source.lines().enumerate() {
            let line = index + 1;
            let code = raw
                .split([';', '#'])
                .next()
                .unwrap_or("")
                .trim();
            if code.is_empty() {
                continue;
            }
            let (label, rest) = take_label(code);
            if let Some(name) = label {
                program.labels.insert(name.to_string(), program.offset);
            }
            let code = rest.trim();
            if code.is_empty() {
                continue;
            }
            if let Err(message) = program.collect(line, code) {
                program.errors.push(AsmError { line, message });
            }
        }
        program
    }

    fn collect(&mut self, line: usize, code: &str) -> Result<(), String> {
        let parsed = parse_line(code)?;
        match parsed.mnemonic.as_str() {
            "_REPLACE" => {
                let (from, to) = two_operands(&parsed.operands)?;
                self.replacements
                    .insert(from.to_string(), to.to_string());
            }
            "_LOC" => {
                let location = value(
                    single_operand(&parsed.operands)?,
                    0,
                    i64::from(u32::MAX),
                )?;
                if location & 1 != 0 {
                    return Err("location must be even".into());
                }
                self.offset = location as u32;
            }
            "_IW" => {
                let value = value(single_operand(&parsed.operands)?, 0, 0xffff)? as u16;
                let end = self
                    .offset
                    .checked_add(2)
                    .ok_or_else(|| "location overflows the address space".to_string())?;
                self.slots.push(Slot::Word {
                    offset: self.offset,
                    value,
                });
                self.offset = end;
            }
            mnemonic => {
                let operands = self.replaced(&parsed.operands);
                let bytes = if matches!(mnemonic, "CALL" | "JMP" | "LDS" | "STS") {
                    4
                } else {
                    2
                };
                let end = self
                    .offset
                    .checked_add(bytes)
                    .ok_or_else(|| "location overflows the address space".to_string())?;
                self.slots.push(Slot::Instruction(Instruction {
                    line,
                    offset: self.offset,
                    mnemonic: mnemonic.to_string(),
                    operands,
                }));
                self.offset = end;
            }
        }
        Ok(())
    }

    fn replaced(&self, operands: &Operands) -> Operands {
        let replace = |text: &Option<String>| {
            text.as_ref()
                .map(|text| self.replacements.get(text).cloned().unwrap_or_else(|| text.clone()))
        };
        Operands {
            first: replace(&operands.first),
            second: replace(&operands.second),
        }
    }

    fn finish(self) -> Result<Assembly, Vec<AsmError>> {
        let Program {
            slots,
            labels,
            errors,
            ..
        } = self;
        if !errors.is_empty() {
            return Err(errors);
        }
        let mut encoded: Vec<(u32, Vec<u16>)> = Vec::new();
        let mut end = 0u32;
        let mut errors = Vec::new();
        for slot in slots {
            match slot {
                Slot::Word { offset, value } => {
                    end = end.max(offset + 2);
                    encoded.push((offset, vec![value]));
                }
                Slot::Instruction(instruction) => {
                    let encoder = Encoder {
                        labels: &labels,
                        offset: instruction.offset,
                    };
                    match encoder.encode(&instruction.mnemonic, &instruction.operands) {
                        Ok(words) => {
                            end = end.max(instruction.offset + words.len() as u32 * 2);
                            encoded.push((instruction.offset, words));
                        }
                        Err(message) => errors.push(AsmError {
                            line: instruction.line,
                            message,
                        }),
                    }
                }
            }
        }
        if !errors.is_empty() {
            return Err(errors);
        }

        let mut words = vec![0u16; (end / 2) as usize];
        for (offset, chunk) in encoded {
            let start = (offset / 2) as usize;
            words[start..start + chunk.len()].copy_from_slice(&chunk);
        }
        Ok(Assembly { words, labels })
    }
}

struct Encoder<'a> {
    labels: &'a BTreeMap<String, u32>,
    offset: u32,
}

impl Encoder<'_> {
    fn encode(&self, mnemonic: &str, ops: &Operands) -> Result<Vec<u16>, String> {
        if let Some(&(_, word)) = FIXED.iter().find(|(name, _)| *name == mnemonic) {
            return one(fixed(ops, word)?);
        }
        if let Some(&(_, base)) = BINARY.iter().find(|(name, _)| *name == mnemonic) {
            return one(binary(ops, base)?);
        }
        if let Some(&(_, base)) = IMMEDIATE.iter().find(|(name, _)| *name == mnemonic) {
            return one(immediate(ops, base)?);
        }
        if let Some(&(_, base)) = UNARY.iter().find(|(name, _)| *name == mnemonic) {
            let register = parse_register(single_operand(ops)?, 0, 31)?;
            return one(base | dest_bits(register));
        }
        if let Some(&(_, base, flag)) = BRANCH_ALIASES
            .iter()
            .find(|(name, _, _)| *name == mnemonic)
        {
            let words = self.relative_words(single_operand(ops)?, -64, 63)?;
            let bits = ((words as u16) & 0x7f) << 3;
            return one(base | flag | bits);
        }
        match mnemonic {
            "ADIW" => one(word_pair(ops, 0x9600)?),
            "SBIW" => one(word_pair(ops, 0x9700)?),
            "BCLR" => one(flag_bit(ops, 0x9488)?),
            "BSET" => one(flag_bit(ops, 0x9408)?),
            "BLD" => one(reg_bit(ops, 0xf800)?),
            "BST" => one(reg_bit(ops, 0xfa00)?),
            "SBRC" => one(reg_bit(ops, 0xfc00)?),
            "SBRS" => one(reg_bit(ops, 0xfe00)?),
            "CBI" => one(io_bit(ops, 0x9800)?),
            "SBI" => one(io_bit(ops, 0x9a00)?),
            "SBIC" => one(io_bit(ops, 0x9900)?),
            "SBIS" => one(io_bit(ops, 0x9b00)?),
            "IN" => one(in_out(ops, 0xb000, false)?),
            "OUT" => one(in_out(ops, 0xb800, true)?),
            "BRBC" => one(self.branch(ops, 0xf400)?),
            "BRBS" => one(self.branch(ops, 0xf000)?),
            "CALL" => self.call_jump(ops, 0x940e),
            "JMP" => self.call_jump(ops, 0x940c),
            "RCALL" => one(self.relative_jump(ops, 0xd000)?),
            "RJMP" => one(self.relative_jump(ops, 0xc000)?),
            "LDS" => load_store_direct(ops, 0x9000, false),
            "STS" => load_store_direct(ops, 0x9200, true),
            "LD" => load_indirect(ops, false),
            "LDD" => load_displaced(ops, false),
            "ST" => load_indirect(ops, true),
            "STD" => load_displaced(ops, true),
            "LPM" => one(self.program_memory(ops, 0x95c8, 4)?),
            "ELPM" => one(self.program_memory(ops, 0x95d8, 6)?),
            "SPM" => program_store(ops),
            "LAC" => one(exchange(ops, 0x9206)?),
            "LAS" => one(exchange(ops, 0x9205)?),
            "LAT" => one(exchange(ops, 0x9207)?),
            "XCH" => one(exchange(ops, 0x9204)?),
            "MOVW" => one(move_word(ops)?),
            "MULS" => {
                let (d, r) = two_regs(ops, (16, 31), (16, 31))?;
                one(0x0200 | (dest_bits(d) & 0xf0) | (src_bits(r) & 0x0f))
            }
            "MULSU" => one(fractional_mul(ops, 0x0300)?),
            "FMUL" => one(fractional_mul(ops, 0x0308)?),
            "FMULS" => one(fractional_mul(ops, 0x0380)?),
            "FMULSU" => one(fractional_mul(ops, 0x0388)?),
            "CRB" => {
                let (d, k) = two_operands(ops)?;
                let d = parse_register(d, 16, 31)?;
                let k = value(k, 0, 255)? as u8;
                one(0x7000 | (dest_bits(d) & 0xf0) | immediate_bits(!k))
            }
            "DES" => {
                let k = value(single_operand(ops)?, 0, 15)? as u16;
                one(0x940b | (k << 4))
            }
            "SER" => {
                let d = parse_register(single_operand(ops)?, 16, 31)?;
                one(0xef0f | (dest_bits(d) & 0xf0))
            }
            "CLR" => one(same_register(ops, 0x2400)?),
            "TST" => one(same_register(ops, 0x2000)?),
            "LSL" => one(same_register(ops, 0x0c00)?),
            "ROL" => one(same_register(ops, 0x1c00)?),
            _ => Err(format!("unknown instruction: {mnemonic}")),
        }
    }

    fn relative_words(&self, operand: &str, min: i64, max: i64) -> Result<i64, String> {
        let bytes = if let Some(bytes) = number(operand) {
            bytes
        } else {
            let label = self
                .labels
                .get(operand.trim())
                .ok_or_else(|| format!("unknown label: {}", operand.trim()))?;
            i64::from(*label) - (i64::from(self.offset) + 2)
        };
        let words = bytes >> 1;
        if words < min || words > max {
            return Err(format!("branch out of range: {words} words"));
        }
        Ok(words)
    }

    fn branch(&self, ops: &Operands, base: u16) -> Result<u16, String> {
        let (flag, target) = two_operands(ops)?;
        let flag = value(flag, 0, 7)? as u16;
        let words = self.relative_words(target, -64, 63)? as u16;
        Ok(base | flag | ((words & 0x7f) << 3))
    }

    fn relative_jump(&self, ops: &Operands, base: u16) -> Result<u16, String> {
        let words = self.relative_words(single_operand(ops)?, -2048, 2047)? as u16;
        Ok(base | (words & 0x0fff))
    }

    fn call_jump(&self, ops: &Operands, base: u16) -> Result<Vec<u16>, String> {
        let operand = single_operand(ops)?;
        let bytes = if let Some(bytes) = number(operand) {
            bytes
        } else {
            let label = self
                .labels
                .get(operand.trim())
                .ok_or_else(|| format!("unknown label: {}", operand.trim()))?;
            i64::from(*label)
        };
        if !(0..=0x40_0000).contains(&bytes) {
            return Err(format!("address out of range: {bytes}"));
        }
        let target = (bytes >> 1) as u32;
        let low = (target & 0xffff) as u16;
        let high = ((target >> 16) & 0x3f) as u16;
        let first = base | ((high & 0x3e) << 3) | (high & 1);
        Ok(vec![first, low])
    }

    fn program_memory(&self, ops: &Operands, plain: u16, z_bits: u16) -> Result<u16, String> {
        if ops.first.is_none() && ops.second.is_none() {
            return Ok(plain);
        }
        let (register, pointer) = two_operands(ops)?;
        let register = parse_register(register, 0, 31)?;
        let bits = match pointer.trim() {
            "Z" => z_bits,
            "Z+" => z_bits + 1,
            other => return Err(format!("expected Z or Z+, found {other}")),
        };
        Ok(0x9000 | dest_bits(register) | bits)
    }
}

fn take_label(code: &str) -> (Option<&str>, &str) {
    let Some((name, rest)) = code.split_once(':') else {
        return (None, code);
    };
    let valid = !name.is_empty()
        && name
            .bytes()
            .all(|byte| byte.is_ascii_alphanumeric() || byte == b'_');
    if valid {
        (Some(name), rest)
    } else {
        (None, code)
    }
}

fn parse_line(code: &str) -> Result<ParsedLine, String> {
    let (mnemonic, rest) = match code.find(char::is_whitespace) {
        Some(index) => (&code[..index], code[index..].trim()),
        None => (code, ""),
    };
    let valid = !mnemonic.is_empty()
        && mnemonic
            .bytes()
            .all(|byte| byte.is_ascii_alphanumeric() || byte == b'_');
    if !valid {
        return Err(format!("not an instruction: {code}"));
    }
    let operands = if rest.is_empty() {
        Operands {
            first: None,
            second: None,
        }
    } else if let Some((first, second)) = rest.split_once(',') {
        let first = first.trim();
        let second = second.trim();
        if first.is_empty() || second.is_empty() {
            return Err("expected an operand on both sides of the comma".into());
        }
        if second.contains(',') {
            return Err("too many operands".into());
        }
        Operands {
            first: Some(first.to_string()),
            second: Some(second.to_string()),
        }
    } else {
        Operands {
            first: Some(rest.to_string()),
            second: None,
        }
    };
    Ok(ParsedLine {
        mnemonic: mnemonic.to_ascii_uppercase(),
        operands,
    })
}

struct ParsedLine {
    mnemonic: String,
    operands: Operands,
}

fn one(word: u16) -> Result<Vec<u16>, String> {
    Ok(vec![word])
}

fn fixed(ops: &Operands, word: u16) -> Result<u16, String> {
    if ops.first.is_some() || ops.second.is_some() {
        return Err("expected no operands".into());
    }
    Ok(word)
}

fn single_operand(ops: &Operands) -> Result<&str, String> {
    match (&ops.first, &ops.second) {
        (Some(first), None) => Ok(first),
        (None, None) => Err("missing operand".into()),
        _ => Err("expected one operand".into()),
    }
}

fn two_operands(ops: &Operands) -> Result<(&str, &str), String> {
    match (&ops.first, &ops.second) {
        (Some(first), Some(second)) => Ok((first, second)),
        (None, None) => Err("missing operands".into()),
        _ => Err("expected two operands".into()),
    }
}

fn number(text: &str) -> Option<i64> {
    let text = text.trim();
    let (negative, digits) = if let Some(rest) = text.strip_prefix('-') {
        (true, rest)
    } else {
        (false, text.strip_prefix('+').unwrap_or(text))
    };
    let (radix, digits) = match digits
        .strip_prefix("0x")
        .or_else(|| digits.strip_prefix("0X"))
    {
        Some(rest) => (16, rest),
        None => (10, digits),
    };
    if digits.is_empty() {
        return None;
    }
    let magnitude = i64::from_str_radix(digits, radix).ok()?;
    Some(if negative { -magnitude } else { magnitude })
}

fn value(text: &str, min: i64, max: i64) -> Result<i64, String> {
    let number = number(text).ok_or_else(|| format!("not a number: {text}"))?;
    if number < min || number > max {
        return Err(format!("{number} out of range {min}..{max}"));
    }
    Ok(number)
}

fn parse_register(text: &str, min: u8, max: u8) -> Result<u8, String> {
    let text = text.trim();
    let digits = text
        .strip_prefix('r')
        .or_else(|| text.strip_prefix('R'))
        .ok_or_else(|| format!("not a register: {text}"))?;
    if digits.is_empty() || digits.len() > 2 || !digits.bytes().all(|b| b.is_ascii_digit()) {
        return Err(format!("not a register: {text}"));
    }
    let number: u8 = digits
        .parse()
        .map_err(|_| format!("not a register: {text}"))?;
    if number < min || number > max {
        return Err(format!(
            "register r{number} out of range r{min}..r{max}"
        ));
    }
    Ok(number)
}

fn two_regs(
    ops: &Operands,
    dest_range: (u8, u8),
    src_range: (u8, u8),
) -> Result<(u8, u8), String> {
    let (dest, src) = two_operands(ops)?;
    Ok((
        parse_register(dest, dest_range.0, dest_range.1)?,
        parse_register(src, src_range.0, src_range.1)?,
    ))
}

fn dest_bits(register: u8) -> u16 {
    u16::from(register & 0x1f) << 4
}

fn src_bits(register: u8) -> u16 {
    u16::from(register & 0x0f) | (u16::from((register >> 4) & 1) << 9)
}

fn immediate_bits(value: u8) -> u16 {
    ((u16::from(value) & 0xf0) << 4) | u16::from(value & 0x0f)
}

fn binary(ops: &Operands, base: u16) -> Result<u16, String> {
    let (dest, src) = two_regs(ops, (0, 31), (0, 31))?;
    Ok(base | dest_bits(dest) | src_bits(src))
}

fn immediate(ops: &Operands, base: u16) -> Result<u16, String> {
    let (dest, k) = two_operands(ops)?;
    let dest = parse_register(dest, 16, 31)?;
    let k = value(k, 0, 255)? as u8;
    Ok(base | (dest_bits(dest) & 0xf0) | immediate_bits(k))
}

fn same_register(ops: &Operands, base: u16) -> Result<u16, String> {
    let register = parse_register(single_operand(ops)?, 0, 31)?;
    Ok(base | dest_bits(register) | src_bits(register))
}

fn flag_bit(ops: &Operands, base: u16) -> Result<u16, String> {
    let bit = value(single_operand(ops)?, 0, 7)? as u16;
    Ok(base | (bit << 4))
}

fn reg_bit(ops: &Operands, base: u16) -> Result<u16, String> {
    let (register, bit) = two_operands(ops)?;
    let register = parse_register(register, 0, 31)?;
    let bit = value(bit, 0, 7)? as u16;
    Ok(base | dest_bits(register) | bit)
}

fn io_bit(ops: &Operands, base: u16) -> Result<u16, String> {
    let (address, bit) = two_operands(ops)?;
    let address = value(address, 0, 31)? as u16;
    let bit = value(bit, 0, 7)? as u16;
    Ok(base | (address << 3) | bit)
}

fn in_out(ops: &Operands, base: u16, out: bool) -> Result<u16, String> {
    let (register, io) = if out {
        let (io, register) = two_operands(ops)?;
        (register, io)
    } else {
        two_operands(ops)?
    };
    let register = parse_register(register, 0, 31)?;
    let io = value(io, 0, 63)? as u16;
    Ok(base | dest_bits(register) | ((io & 0x30) << 5) | (io & 0x0f))
}

fn word_pair(ops: &Operands, base: u16) -> Result<u16, String> {
    let (dest, k) = two_operands(ops)?;
    let dest = parse_register(dest, 0, 31)?;
    if !matches!(dest, 24 | 26 | 28 | 30) {
        return Err("word register must be r24, r26, r28 or r30".into());
    }
    let k = value(k, 0, 63)? as u16;
    let dest = (u16::from(dest) - 24) / 2;
    Ok(base | (dest << 4) | ((k & 0x30) << 2) | (k & 0x0f))
}

fn load_store_direct(ops: &Operands, base: u16, store: bool) -> Result<Vec<u16>, String> {
    let (first, second) = two_operands(ops)?;
    let (address, register) = if store {
        (first, second)
    } else {
        (second, first)
    };
    let address = value(address, 0, 65535)? as u16;
    let register = parse_register(register, 0, 31)?;
    Ok(vec![base | dest_bits(register), address])
}

fn load_indirect(ops: &Operands, store: bool) -> Result<Vec<u16>, String> {
    let (first, second) = two_operands(ops)?;
    let (pointer, register) = if store {
        (first, second)
    } else {
        (second, first)
    };
    let register = parse_register(register, 0, 31)?;
    let base = if store { 0x0200 } else { 0x0000 };
    one(base | dest_bits(register) | indirect_pointer(pointer)?)
}

fn load_displaced(ops: &Operands, store: bool) -> Result<Vec<u16>, String> {
    let (first, second) = two_operands(ops)?;
    let (pointer, register) = if store {
        (first, second)
    } else {
        (second, first)
    };
    let register = parse_register(register, 0, 31)?;
    let base = if store { 0x0200 } else { 0x0000 };
    one(base | dest_bits(register) | displaced_pointer(pointer)?)
}

fn indirect_pointer(operand: &str) -> Result<u16, String> {
    match operand.trim() {
        "X" => Ok(0x900c),
        "X+" => Ok(0x900d),
        "-X" => Ok(0x900e),
        "Y" => Ok(0x8008),
        "Y+" => Ok(0x9009),
        "-Y" => Ok(0x900a),
        "Z" => Ok(0x8000),
        "Z+" => Ok(0x9001),
        "-Z" => Ok(0x9002),
        other => Err(format!(
            "expected X, X+, -X, Y, Y+, -Y, Z, Z+ or -Z, found {other}"
        )),
    }
}

fn displaced_pointer(operand: &str) -> Result<u16, String> {
    let text = operand.trim();
    let (base, rest) = if let Some(rest) = text.strip_prefix("Y+") {
        (0x8008, rest)
    } else if let Some(rest) = text.strip_prefix("Z+") {
        (0x8000, rest)
    } else {
        return Err(format!("expected Y+q or Z+q, found {text}"));
    };
    if rest.is_empty() || !rest.bytes().all(|byte| byte.is_ascii_digit()) {
        return Err(format!("expected Y+q or Z+q, found {text}"));
    }
    let q = value(rest, 0, 63)? as u16;
    Ok(base | ((q & 0x20) << 8) | ((q & 0x18) << 7) | (q & 0x07))
}

fn program_store(ops: &Operands) -> Result<Vec<u16>, String> {
    match (&ops.first, &ops.second) {
        (None, None) => Ok(vec![0x95e8]),
        (Some(pointer), None) if pointer == "Z+" => Ok(vec![0x95f8]),
        _ => Err("SPM takes no operands or Z+".into()),
    }
}

fn exchange(ops: &Operands, base: u16) -> Result<u16, String> {
    let (pointer, register) = two_operands(ops)?;
    if pointer.trim() != "Z" {
        return Err(format!("first operand must be Z, found {}", pointer.trim()));
    }
    let register = parse_register(register, 0, 31)?;
    Ok(base | dest_bits(register))
}

fn move_word(ops: &Operands) -> Result<u16, String> {
    let (dest, src) = two_regs(ops, (0, 31), (0, 31))?;
    Ok(0x0100 | ((dest_bits(dest) >> 1) & 0xf0) | ((dest_bits(src) >> 5) & 0x0f))
}

fn fractional_mul(ops: &Operands, base: u16) -> Result<u16, String> {
    let (dest, src) = two_regs(ops, (16, 23), (16, 23))?;
    Ok(base | (dest_bits(dest) & 0x70) | (src_bits(src) & 0x07))
}
