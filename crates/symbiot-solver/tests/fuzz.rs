//! Random circuits must never panic or return NaN.

use symbiot_core::{
    BjtParams, BjtPolarity, Element, LedColor, MosfetParams, MosfetPolarity, Netlist,
};
use symbiot_solver::{solve_nonlinear, solve_transient, NewtonOptions};

const CIRCUITS: usize = 10_000;
const SEED: u64 = 0x5eed_2026_1222;

const LED_COLORS: [LedColor; 7] = [
    LedColor::Red,
    LedColor::Orange,
    LedColor::Amber,
    LedColor::Yellow,
    LedColor::Green,
    LedColor::Blue,
    LedColor::White,
];

/// Small deterministic xorshift so a failure is reproducible from [`SEED`].
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }

    fn below(&mut self, bound: usize) -> usize {
        (self.next() % bound as u64) as usize
    }

    fn pick<T: Copy>(&mut self, choices: &[T]) -> T {
        choices[self.below(choices.len())]
    }

    fn decade(&mut self, low: i32, high: i32) -> f64 {
        let exponent = low + self.below((high - low + 1) as usize) as i32;
        (1 + self.below(9)) as f64 * 10.0_f64.powi(exponent)
    }

    fn voltage(&mut self) -> f64 {
        (self.below(49) as f64 - 24.0) * 0.5
    }

    fn current(&mut self) -> f64 {
        (self.below(41) as f64 - 20.0) * 0.0005
    }
}

fn two_distinct_nodes(rng: &mut Rng, num_nodes: usize) -> (usize, usize) {
    let a = rng.below(num_nodes);
    let mut b = rng.below(num_nodes - 1);
    if b >= a {
        b += 1;
    }
    (a, b)
}

fn three_distinct_nodes(rng: &mut Rng, num_nodes: usize) -> [usize; 3] {
    let mut nodes = [0usize; 3];
    for index in 0..nodes.len() {
        loop {
            let candidate = rng.below(num_nodes);
            if !nodes[..index].contains(&candidate) {
                nodes[index] = candidate;
                break;
            }
        }
    }
    nodes
}

fn random_element(rng: &mut Rng, num_nodes: usize) -> Element {
    match rng.below(10) {
        0 | 1 => {
            let (a, b) = two_distinct_nodes(rng, num_nodes);
            Element::Resistor {
                a,
                b,
                r: rng.decade(1, 6),
            }
        }
        2 => {
            let (a, b) = two_distinct_nodes(rng, num_nodes);
            Element::Capacitor {
                a,
                b,
                c: rng.decade(-8, -5),
            }
        }
        3 => {
            let (a, b) = two_distinct_nodes(rng, num_nodes);
            Element::Inductor {
                a,
                b,
                l: rng.decade(-5, -2),
            }
        }
        4 => {
            let (a, b) = two_distinct_nodes(rng, num_nodes);
            Element::Diode {
                a,
                b,
                is: rng.decade(-14, -12),
                n: 1.0 + rng.below(16) as f64 / 10.0,
            }
        }
        5 => {
            let (a, b) = two_distinct_nodes(rng, num_nodes);
            Element::Led {
                a,
                b,
                color: rng.pick(&LED_COLORS),
            }
        }
        6 => {
            let [collector, base, emitter] = three_distinct_nodes(rng, num_nodes);
            Element::Bjt {
                collector,
                base,
                emitter,
                polarity: if rng.below(2) == 0 {
                    BjtPolarity::Npn
                } else {
                    BjtPolarity::Pnp
                },
                params: Box::new(BjtParams {
                    is: rng.decade(-15, -12),
                    beta_f: 20.0 + rng.below(181) as f64,
                    beta_r: 1.0 + rng.below(5) as f64,
                    early_voltage: 50.0 + rng.below(151) as f64,
                }),
            }
        }
        7 => {
            let [drain, gate, source] = three_distinct_nodes(rng, num_nodes);
            let polarity = if rng.below(2) == 0 {
                MosfetPolarity::Nmos
            } else {
                MosfetPolarity::Pmos
            };
            let magnitude = (5 + rng.below(20)) as f64 / 10.0;
            let vto = if matches!(polarity, MosfetPolarity::Nmos) {
                magnitude
            } else {
                -magnitude
            };
            Element::Mosfet {
                drain,
                gate,
                source,
                polarity,
                params: Box::new(MosfetParams {
                    kp: rng.decade(-3, -2),
                    vto,
                    lambda: rng.below(21) as f64 * 0.001,
                    body_is: rng.decade(-14, -12),
                }),
            }
        }
        8 => {
            let (a, b) = two_distinct_nodes(rng, num_nodes);
            Element::CurrentSource {
                a,
                b,
                i: rng.current(),
                waveform: None,
            }
        }
        _ => {
            let (a, b) = two_distinct_nodes(rng, num_nodes);
            Element::Resistor {
                a,
                b,
                r: rng.decade(1, 6),
            }
        }
    }
}

fn random_netlist(rng: &mut Rng) -> Netlist {
    let num_nodes = 3 + rng.below(4);
    let mut elements = Vec::new();
    for node in 1..num_nodes {
        let parent = rng.below(node);
        elements.push(Element::Resistor {
            a: node,
            b: parent,
            r: rng.decade(1, 6),
        });
    }
    elements.push(Element::VoltageSource {
        a: 1,
        b: 0,
        v: rng.voltage(),
        waveform: None,
    });
    for _ in 0..1 + rng.below(4) {
        elements.push(random_element(rng, num_nodes));
    }
    Netlist {
        num_nodes,
        elements,
    }
}

#[test]
fn ten_thousand_random_circuits_never_panic_or_return_nan() {
    let mut rng = Rng(SEED);
    let mut dc_converged = 0usize;
    let mut transient_converged = 0usize;
    for circuit in 0..CIRCUITS {
        let netlist = random_netlist(&mut rng);
        assert_eq!(
            netlist.validate(),
            Ok(()),
            "circuit {circuit} is invalid: {netlist:?}"
        );

        match solve_nonlinear(&netlist, NewtonOptions::default()) {
            Ok(x) => {
                dc_converged += 1;
                assert!(
                    x.iter().all(|v| v.is_finite()),
                    "circuit {circuit} returned a non-finite DC solution {x:?}: {netlist:?}"
                );
            }
            Err(error) => {
                assert!(
                    !error.to_string().is_empty(),
                    "circuit {circuit} has an empty error"
                );
            }
        }

        match solve_transient(&netlist, 1e-5, 1) {
            Ok(frames) => {
                transient_converged += 1;
                for frame in &frames {
                    assert!(
                        frame.x.iter().all(|v| v.is_finite())
                            && frame.currents.iter().all(|v| v.is_finite()),
                        "circuit {circuit} returned a non-finite frame: {frames:?}"
                    );
                }
            }
            Err(error) => {
                assert!(
                    !error.to_string().is_empty(),
                    "circuit {circuit} has an empty error"
                );
            }
        }
    }
    assert!(dc_converged > 0, "no random circuit converged in DC");
    assert!(
        transient_converged > 0,
        "no random circuit converged in transient"
    );
}
