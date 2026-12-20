//! External clock inputs: Timer0 (T0/PD4) and Timer1 (T1/PD5) count edges
//! selected by CS=6 (falling) and CS=7 (rising) instead of CPU cycles.

use symbiot_avr::{assemble, Cpu, Pin, PinEvent, PinState, Port};

// Data-space addresses (datasheet I/O address + 0x20).
const TIFR0: usize = 0x35;
const TCCR0A: usize = 0x44;
const TCCR0B: usize = 0x45;
const TCNT0: usize = 0x46;
const OCR0A: usize = 0x47;
const SMCR: usize = 0x53;
const TIMSK0: usize = 0x6e;
const TCCR1B: usize = 0x81;
const TCNT1L: usize = 0x84;
const TCNT1H: usize = 0x85;

const TOV: u8 = 0x01;

fn words(source: &str) -> Vec<u16> {
    assemble(source).expect("the test program assembles").words
}

fn nops(count: usize) -> Cpu {
    Cpu::new(vec![0u16; count])
}

fn t0() -> Pin {
    Pin::new(Port::D, 4)
}

fn t1() -> Pin {
    Pin::new(Port::D, 5)
}

#[test]
fn timer0_external_clock_counts_falling_edges_on_t0_when_cs_is_6() {
    let mut cpu = Cpu::new(vec![0u16; 4]);
    cpu.data[TCCR0B] = 0x06;

    cpu.set_pin(t0(), true); // rising edge is not selected
    assert_eq!(cpu.data[TCNT0], 0);

    cpu.set_pin(t0(), false);
    assert_eq!(cpu.data[TCNT0], 1, "falling edge counts");

    cpu.set_pin(t0(), true);
    cpu.set_pin(t0(), false);
    assert_eq!(cpu.data[TCNT0], 2);
}

#[test]
fn timer0_external_clock_counts_rising_edges_on_t0_when_cs_is_7() {
    let mut cpu = Cpu::new(vec![0u16; 4]);
    cpu.data[TCCR0B] = 0x07;

    cpu.set_pin(t0(), true);
    assert_eq!(cpu.data[TCNT0], 1, "rising edge counts");

    cpu.set_pin(t0(), false); // falling edge is not selected
    assert_eq!(cpu.data[TCNT0], 1);

    cpu.set_pin(t0(), true);
    assert_eq!(cpu.data[TCNT0], 2);
}

#[test]
fn timer1_external_clock_counts_rising_edges_on_t1_when_cs_is_7() {
    let mut cpu = Cpu::new(vec![0u16; 4]);
    cpu.data[TCCR1B] = 0x07;

    cpu.set_pin(t1(), true);
    assert_eq!(cpu.data[TCNT1L], 1);
    assert_eq!(cpu.data[TCNT1H], 0);

    cpu.set_pin(t1(), false);
    assert_eq!(cpu.data[TCNT1L], 1);

    cpu.set_pin(t1(), true);
    assert_eq!(cpu.data[TCNT1L], 2);
}

#[test]
fn timer1_external_clock_counts_falling_edges_on_t1_when_cs_is_6() {
    let mut cpu = Cpu::new(vec![0u16; 4]);
    cpu.data[TCCR1B] = 0x06;

    cpu.set_pin(t1(), true);
    assert_eq!(cpu.data[TCNT1L], 0);

    cpu.set_pin(t1(), false);
    assert_eq!(cpu.data[TCNT1L], 1);

    cpu.set_pin(t1(), true);
    cpu.set_pin(t1(), false);
    assert_eq!(cpu.data[TCNT1L], 2);
}

#[test]
fn external_clock_ignores_edges_when_the_pin_is_an_output() {
    let program = words("LDI r16, 0x10\nOUT 0x0a, r16"); // DDRD bit 4 output
    let mut cpu = Cpu::new(program);
    cpu.data[TCCR0B] = 0x07; // rising edge
    cpu.run_cycles(2);
    assert_eq!(cpu.pin_state(t0()), PinState::Low);

    cpu.set_pin(t0(), true);
    cpu.set_pin(t0(), false);

    assert_eq!(cpu.data[TCNT0], 0, "a driven output is not an external clock");
}

#[test]
fn external_clock_counts_edges_on_a_pull_up_input() {
    let program = words("LDI r16, 0x10\nOUT 0x0b, r16"); // PORTD bit 4 pull-up
    let mut cpu = Cpu::new(program);
    cpu.data[TCCR0B] = 0x07; // rising edge
    cpu.run_cycles(2);
    assert_eq!(cpu.pin_state(t0()), PinState::InputPullUp);

    cpu.set_pin(t0(), true);

    assert_eq!(cpu.data[TCNT0], 1);
}

#[test]
fn external_clock_timers_do_not_count_cpu_cycles() {
    let mut cpu = nops(100);
    cpu.data[TCCR0B] = 0x06; // T0 external falling
    cpu.data[TCCR1B] = 0x06; // T1 external falling

    cpu.run_cycles(100);

    assert_eq!(cpu.data[TCNT0], 0);
    assert_eq!(cpu.data[TCNT1L], 0);
    assert_eq!(cpu.data[TCNT1H], 0);
}

#[test]
fn external_clock_tick_flushes_compare_output_events_at_the_current_cycle() {
    let program = words("LDI r16, 0x40\nOUT 0x0a, r16\nloop: RJMP loop");
    let mut cpu = Cpu::new(program);
    cpu.run_cycles(2); // DDRD bit 6 output low
    cpu.data[TCCR0A] = 0x40; // COM0A=1 toggle, normal mode
    cpu.data[TCCR0B] = 0x07; // rising external clock
    cpu.data[OCR0A] = 0;
    cpu.data[TCNT0] = 0;

    cpu.set_pin(t0(), true); // tick at count 0 toggles OC0A

    assert_eq!(cpu.cycles, 2, "pin edges do not advance the core clock");
    let queued = cpu.run_cycles(0).events;
    assert_eq!(
        queued,
        vec![PinEvent {
            pin: Pin::new(Port::D, 6),
            state: PinState::High,
            at: 2,
        }],
        "the tick stamped the output change at the current cycle count"
    );
}

#[test]
fn external_clock_timer_is_not_idle_during_sleep_and_wakes_on_overflow() {
    let program = words(
        "\
        SEI
        SLEEP
loop:   RJMP loop
        _LOC 64         ; vector 16 (Timer0 overflow), word 32
        LDI r16, 1
        STS 0x0100, r16
        RETI
",
    );
    let mut cpu = Cpu::new(program);
    cpu.data[TCCR0B] = 0x06; // external falling clock
    cpu.data[TCNT0] = 0xfe;
    cpu.data[TIMSK0] = TOV;
    cpu.data[SMCR] = 0x01; // sleep enable, idle

    cpu.run_cycles(2); // SEI, SLEEP
    assert!(cpu.sleeping());
    assert!(!cpu.is_idle(), "the external clock keeps the core wakeable");

    let waiting = cpu.run_cycles(10);
    assert_eq!(waiting.cycles, 10, "idle cycles retire while waiting");
    assert!(cpu.sleeping());

    cpu.set_pin(t0(), true); // rising edge ignored
    assert_eq!(cpu.data[TCNT0], 0xfe);
    cpu.set_pin(t0(), false); // tick 0xfe -> 0xff
    assert_eq!(cpu.data[TCNT0], 0xff);
    cpu.set_pin(t0(), true);
    cpu.set_pin(t0(), false); // tick 0xff wraps and sets TOV
    assert_eq!(cpu.data[TCNT0], 0);
    assert_eq!(cpu.data[TIFR0] & TOV, TOV);

    cpu.run_cycles(20);
    assert!(!cpu.sleeping(), "the overflow woke the core");
    assert_eq!(cpu.data[0x0100], 1, "the overflow ISR ran");
    assert_eq!(cpu.data[TIFR0] & TOV, 0, "entry cleared TOV0");
}
