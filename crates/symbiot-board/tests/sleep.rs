//! Sleeping cores and the analog clock.
//!
//! An idle core (asleep with interrupts disabled) stops consuming cycles while
//! the analog side keeps advancing and can stop at a watched threshold. A core
//! asleep in idle mode with a running timer keeps its clock and wakes on the
//! overflow interrupt.

mod support;

use support::{open, setup, words};
use symbiot_avr::Cpu;
use symbiot_board::Board;
use symbiot_core::{Element, Netlist};
use symbiot_solver::{BackwardEuler, CoSim, Edge, Event, Stop, Time};

fn rc_netlist() -> Netlist {
    Netlist {
        num_nodes: 3,
        elements: vec![
            Element::VoltageSource {
                a: 1,
                b: 0,
                v: 5.0,
                waveform: None,
            },
            Element::Resistor {
                a: 1,
                b: 2,
                r: 10_000.0,
            },
            Element::Capacitor {
                a: 2,
                b: 0,
                c: 1e-6,
            },
        ],
    }
}

#[test]
fn an_idle_core_freezes_cycles_while_the_analog_clock_reaches_threshold_and_deadline() {
    let cpu = Cpu::new(words(
        "\
        LDI r16, 0x01
        OUT 0x33, r16      ; SMCR: sleep enable, idle mode
        SLEEP
loop:   RJMP loop
",
    ));
    let mut board_setup = setup(
        cpu,
        Vec::new(),
        Time::from_nanos(50_000),
        Time::from_nanos(100_000),
    );
    board_setup.watches = vec![
        Event::crosses(2, 3.0, Edge::Rising).within(Time::from_nanos(10_000)),
    ];
    let netlist = rc_netlist();
    let method = BackwardEuler;
    let mut board = open(&netlist, board_setup, &method);
    let deadline = Time::from_nanos(50_000_000);

    let stop = board.advance_to(deadline).unwrap();

    let Stop::Threshold { t, node } = stop else {
        panic!("expected the RC charging threshold, got {stop:?}");
    };
    assert_eq!(node, 2);
    // 5 V through 10 kΩ into 1 µF crosses 3 V at 10 ms * ln(2.5) ≈ 9.16 ms.
    assert!(
        (9_000_000..=9_400_000).contains(&t.as_nanos()),
        "3 V crossing of the RC should land near 9.16 ms, got {} ns",
        t.as_nanos()
    );
    assert_eq!(board.cycles(), 3, "SLEEP was the third and last cycle");

    board.run_to(deadline).unwrap();

    assert_eq!(board.time(), deadline);
    assert_eq!(board.cycles(), 3);
    let settled = board.composite().frames().last().unwrap().x[2];
    let expected = 5.0 * (1.0 - (-5.0f64).exp());
    assert!(
        (settled - expected).abs() < 0.01,
        "capacitor {settled} V after five time constants, expected {expected} V"
    );
}

#[test]
fn a_sleeping_core_wakes_on_its_timer_overflow_and_keeps_counting_cycles() {
    let cpu = Cpu::new(words(
        "\
        LDI r16, 0x03
        STS 0x45, r16      ; TCCR0B: prescale 64
        LDI r16, 0x01
        STS 0x6e, r16      ; TIMSK0: TOIE0
        LDI r16, 0x01
        OUT 0x33, r16      ; SMCR: sleep enable, idle mode
        SEI
sleep_loop:
        SLEEP
        RJMP sleep_loop
        _LOC 64            ; vector 16: TIMER0_OVF
        INC r17
        STS 0x0100, r17
        RETI
",
    ));
    let board_setup = setup(
        cpu,
        Vec::new(),
        Time::from_nanos(50_000),
        Time::from_nanos(100_000),
    );
    let netlist = rc_netlist();
    let method = BackwardEuler;
    let mut board = Board::new(
        &netlist,
        board_setup,
        &method,
        symbiot_solver::NewtonOptions::default(),
    )
    .unwrap();
    let deadline = Time::from_nanos(3_500_000);

    board.run_to(deadline).unwrap();

    assert_eq!(board.time(), deadline);
    assert_eq!(
        board.cpu().data[0x0100],
        3,
        "one overflow every 1.024 ms gives three wake-ups in 3.5 ms"
    );
    // Whole instructions may overshoot the exact deadline cycle by a few cycles.
    assert!(
        (56_000..=56_008).contains(&board.cycles()),
        "the sleeping core kept counting toward 56,000 cycles, got {}",
        board.cycles()
    );
}
