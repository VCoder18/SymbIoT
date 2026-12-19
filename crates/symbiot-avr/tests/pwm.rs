//! Fast-PWM compare outputs: the 8-bit waveform modes `analogWrite` selects
//! override their timer's output pin, take priority over `PORTx`, and return
//! it to the port when the compare output mode is cleared.

use symbiot_avr::{assemble, Cpu, Pin, PinEvent, PinState, Port};

fn words(source: &str) -> Vec<u16> {
    assemble(source).expect("the test program assembles").words
}

fn events_on(events: &[PinEvent], pin: Pin) -> Vec<(u64, PinState)> {
    events
        .iter()
        .filter(|event| event.pin == pin)
        .map(|event| (event.at, event.state))
        .collect()
}

#[test]
fn timer0_fast_pwm_runs_oc0a_at_fifty_percent_on_pd6() {
    // DDRD bit 6, TCCR0A = COM0A1 | WGM01 | WGM00, OCR0A = 127,
    // TCCR0B = CS01 | CS00 (prescale 64), then spin.
    let program = words(
        "\
        LDI r16, 0x40
        OUT 0x0a, r16
        LDI r16, 0x83
        OUT 0x24, r16
        LDI r16, 127
        OUT 0x27, r16
        LDI r16, 0x03
        OUT 0x25, r16
loop:   RJMP loop
",
    );
    let mut cpu = Cpu::new(program);
    let ran = cpu.run_cycles(70_000);
    let edges = events_on(&ran.events, Pin::new(Port::D, 6));

    // DDRD makes the pin an output low, then the waveform takes it high.
    assert_eq!(edges[0], (2, PinState::Low));
    assert_eq!(edges[1], (4, PinState::High));
    // 128 counts high and 128 low, 64 CPU cycles per count. The first low
    // tick falls inside a 2-cycle RJMP, so it is stamped at that
    // instruction's end; later compare and wrap ticks land on the grid.
    let steady = &edges[2..];
    assert_eq!(steady[0], (8200, PinState::Low));
    for (index, pair) in steady.windows(2).enumerate() {
        let (at, state) = pair[0];
        let (next_at, next_state) = pair[1];
        assert_eq!(next_at - at, 8192);
        assert_eq!(
            next_state,
            if state == PinState::High {
                PinState::Low
            } else {
                PinState::High
            },
            "edge {index} did not alternate"
        );
    }
    assert!(steady.len() >= 8, "four PWM periods should have produced edges");
}

#[test]
fn timer1_mode5_fast_pwm_runs_oc1a_on_pb1_with_low_byte_compare() {
    // DDRB bit 1, TCCR1A = COM1A1 | WGM10, OCR1AL = 63, TCCR1B = WGM12 |
    // CS10 (prescale 1): mode 5 counts 0..0xff. OCR1AH stays zero.
    let program = words(
        "\
        LDI r16, 0x02
        STS 0x24, r16
        LDI r16, 0x81
        STS 0x80, r16
        LDI r16, 63
        STS 0x88, r16
        LDI r16, 0x09
        STS 0x81, r16
loop:   RJMP loop
",
    );
    let mut cpu = Cpu::new(program);
    let ran = cpu.run_cycles(1_100);
    let edges = events_on(&ran.events, Pin::new(Port::B, 1));

    assert_eq!(edges[0], (3, PinState::Low));
    // The waveform turns on when TCCR1B supplies WGM12 and the clock together.
    assert_eq!(edges[1], (12, PinState::High));
    let steady = &edges[2..];
    let gaps: Vec<u64> = steady
        .windows(2)
        .map(|pair| pair[1].0 - pair[0].0)
        .take(5)
        .collect();
    assert_eq!(gaps, vec![192, 64, 192, 64, 192]);
    assert!(steady
        .windows(2)
        .all(|pair| pair[0].1 != pair[1].1));
}

#[test]
fn timer2_inverting_fast_pwm_runs_oc2b_on_pd3() {
    // DDRD bit 3, TCCR2A = COM2B1 | COM2B0 | WGM01 | WGM00 (inverting),
    // OCR2B = 31, TCCR2B = CS21 (prescale 8). Timer2 lives in extended I/O.
    let program = words(
        "\
        LDI r16, 0x08
        STS 0x2a, r16
        LDI r16, 0x33
        STS 0xb0, r16
        LDI r16, 31
        STS 0xb4, r16
        LDI r16, 0x02
        STS 0xb1, r16
loop:   RJMP loop
",
    );
    let mut cpu = Cpu::new(program);
    let ran = cpu.run_cycles(6_300);
    let edges = events_on(&ran.events, Pin::new(Port::D, 3));

    // The pin starts low as an output and stays low while count <= OCR.
    assert_eq!(edges[0], (3, PinState::Low));
    assert_eq!(edges[1].1, PinState::High);
    let gaps: Vec<u64> = edges
        .windows(2)
        .skip(1)
        .map(|pair| pair[1].0 - pair[0].0)
        .take(4)
        .collect();
    // Inverted: high for counts 32..255 (224 * 8), low for counts 0..31 (32 * 8).
    assert_eq!(gaps, vec![1792, 256, 1792, 256]);
}

#[test]
fn the_compare_override_beats_port_and_clearing_com_releases_it() {
    let program = words(
        "\
        LDI r16, 0x40
        OUT 0x0a, r16
        LDI r16, 0x40
        OUT 0x0b, r16
        LDI r16, 0x00
        OUT 0x27, r16
        LDI r16, 0x83
        OUT 0x24, r16
        LDI r16, 0x01
        OUT 0x25, r16
        NOP
        LDI r16, 0x03
        OUT 0x24, r16
loop:   RJMP loop
",
    );
    let mut cpu = Cpu::new(program);
    let ran = cpu.run_cycles(40);
    let edges = events_on(&ran.events, Pin::new(Port::D, 6));
    let states: Vec<PinState> = edges.iter().map(|edge| edge.1).collect();
    // Drive low, then PORT high; starting the timer clears the output at the
    // compare match, and clearing COM0A returns the pin to the high PORT bit.
    assert_eq!(
        states,
        vec![
            PinState::Low,
            PinState::High,
            PinState::Low,
            PinState::High
        ]
    );
    assert_eq!(cpu.pin_state(Pin::new(Port::D, 6)), PinState::High);
}
