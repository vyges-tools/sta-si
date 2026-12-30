// SPDX-License-Identifier: Apache-2.0
//! A clock used as data launches on its own clock, each transition on its own edge.
//!
//! **The rule.** The reference seeds a clock's source with one tagged arrival per clock edge
//! (`Search::seedClkArrival`); a register whose data pin the clock reaches is checked against
//! those tags like against any launch. So the clock groups and exceptions of the launching clock
//! hold, and the falling transition leaves at the falling edge.
//!
//! **Witness.** `examples/clock_as_data`, the reference at its pin: setup 0.4500 and hold -0.0100
//! at a/D, on the rising and on the falling transition alike (periods 4 and 1.5: every pairing of
//! edges is 0.5 or 0 apart at the closest); `No paths found` once the clocks are in groups of their own.
//! Before this rule the falling transition was timed as if it left at the rising edge, and the groups
//! were not applied: a violation of a whole pulse between clocks declared unrelated.
use vyges_sta_si::liberty::Lib;
use vyges_sta_si::sta::Timer;

const D: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/examples/clock_as_data/");

fn timer(name: &str) -> Timer {
    let job = vyges_sta_si::tcl::adapt(&format!("{D}{name}.tcl")).unwrap().job;
    let nl = vyges_sta_si::netlist::load(&job.resolve(&job.netlist)).unwrap();
    let mut lib = Lib::default();
    for l in &job.libs {
        lib.cells.extend(Lib::load(&job.resolve(l)).unwrap().cells);
    }
    Timer::build(&nl, &lib, &job, None).unwrap()
}

fn hold(t: &Timer, pin: &str) -> Option<f64> {
    let p = t.pin(pin).unwrap();
    t.report().hold_slacks.iter().find(|&&(i, _)| i == p).map(|x| x.1)
}

#[test]
fn a_clock_at_a_data_pin_is_checked_from_its_own_edges() {
    let t = timer("clock_as_data");
    let s = t.slack(t.pin("a/D").unwrap()).unwrap();
    assert!((s - 0.45).abs() < 1e-6, "setup at a/D: {s}");
    let h = hold(&t, "a/D").unwrap();
    assert!((h + 0.01).abs() < 1e-6, "hold at a/D: {h}");
}

#[test]
fn clock_groups_cut_a_clock_used_as_data() {
    let t = timer("clock_as_data_apart");
    let a = t.slack(t.pin("a/D").unwrap()).filter(|s| s.is_finite());
    assert!(a.is_none(), "setup at a/D: {a:?}");
    assert!(hold(&t, "a/D").is_none(), "hold at a/D: {:?}", hold(&t, "a/D"));
    let b = t.slack(t.pin("b/D").unwrap()).unwrap();
    assert!((b - 1.35).abs() < 1e-6, "setup at b/D, inside one group: {b}");
}
