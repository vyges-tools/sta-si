// SPDX-License-Identifier: Apache-2.0
//! A timing group's `when` condition under constants (the reference's `Sim::isDisabledCond`).
//!
//! A memory states a check or an access time once per mode, and gives a mode that is not used a
//! placeholder of hundreds of ns. With the mode pins tied, only the groups of the tied mode are
//! timed. Reading every group as unconditional reported the placeholder as a violation.
use vyges_sta_si::job::StaJob;
use vyges_sta_si::sta::Timer;
use vyges_sta_si::{liberty::Lib, netlist};

/// `setup` / `q`: the timing groups of D (against CK) and of CK->Q.
fn lib(setup: &str, q: &str) -> String {
    let cell = |name: &str, setup: &str, q: &str| {
        format!(
            r#"cell ({name}) {{ area : 1; cell_footprint : "mem"; ff (IQ, IQN) {{ clocked_on : "CK"; next_state : "D"; }}
  pin (CK) {{ direction : input; clock : true; capacitance : 0.001; }}
  pin (W) {{ direction : input; capacitance : 0.001; }}
  pin (R) {{ direction : input; capacitance : 0.001; }}
  pin (D) {{ direction : input; capacitance : 0.001; {setup} }}
  pin (Q) {{ direction : output; max_capacitance : 1; function : "IQ"; {q} }} }}
"#
        )
    };
    format!(
        r#"library (w) {{ time_unit : "1ns"; capacitive_load_unit (1, pf);
  lu_table_template (t) {{ variable_1 : input_net_transition; variable_2 : total_output_net_capacitance; index_1 ("0.01, 1"); index_2 ("0.001, 1"); }}
{}{}}}"#,
        cell("MEM", setup, q),
        cell("MEM_W9", &setup_group("setup_rising", "W & R", 0.2, 0.2), &q_group("", 0.3, 0.02)),
    )
}

fn when(cond: &str) -> String {
    if cond.is_empty() { String::new() } else { format!("when : \"{cond}\";") }
}

/// A check of D against CK; an edge whose value is 0 has no table.
fn setup_group(kind: &str, cond: &str, rise: f64, fall: f64) -> String {
    let t = |e: &str, v: f64| if v == 0.0 { String::new() } else { format!("{e}_constraint (scalar) {{ values (\"{v}\"); }}") };
    format!("timing () {{ related_pin : \"CK\"; timing_type : {kind}; {} {} {} }}\n", when(cond), t("rise", rise), t("fall", fall))
}

fn q_group(cond: &str, delay: f64, slew: f64) -> String {
    let t = |k: &str, v: f64| format!("{k} (t) {{ values (\"{v}, {v}\", \"{v}, {v}\"); }}");
    format!(
        "timing () {{ related_pin : \"CK\"; timing_type : rising_edge; {} {} {} {} {} }}\n",
        when(cond),
        t("cell_rise", delay),
        t("cell_fall", delay),
        t("rise_transition", slew),
        t("fall_transition", slew)
    )
}

/// `w`, `r`: what the mode pins connect to (a port, or a constant).
fn timer(lib: &str, w: &str, r: &str) -> Timer {
    let nl = format!(
        "module k ( clk, d, w, r, q ); input clk, d, w, r; output q;\n MEM m ( .CK(clk), .D(d), .W({w}), .R({r}), .Q(q) );\nendmodule"
    );
    let job = StaJob::parse(
        "design: k\nnetlist: x\nlib: x\nclock: clk 10.0\ninput_slew: 0.02\noutput_load: 0.001\ninput_delay: 0.0\n",
        ".",
    )
    .unwrap();
    Timer::build(&netlist::parse(&nl).unwrap(), &Lib::parse(lib).unwrap(), &job, None).unwrap()
}

fn d_slack(t: &Timer) -> f64 {
    t.slack(t.pin("m/D").unwrap()).expect("D is checked")
}

fn near(got: f64, want: f64, what: &str) {
    assert!((got - want).abs() < 1e-6, "{what}: {got}, want {want}");
}

/// Rule: a conditional check is off when its condition is 0 with the held pins substituted. W = 1
/// makes `!W & R` 0 whatever R is; with W free the condition is undecided and the check stays.
#[test]
fn a_check_whose_condition_is_false_is_not_made() {
    let l = lib(
        &(setup_group("setup_rising", "!W & R", 500.0, 500.0) + &setup_group("setup_rising", "W & R", 0.1, 0.1)),
        &q_group("", 0.3, 0.02),
    );
    near(d_slack(&timer(&l, "1'b1", "r")), 9.9, "W = 1: the write-through check only");
    near(d_slack(&timer(&l, "w", "r")), -490.0, "W free: every check");
    near(d_slack(&timer(&l, "1'b0", "r")), -490.0, "W = 0: the other one");
}

/// The same for hold: each role is filtered.
#[test]
fn a_hold_check_whose_condition_is_false_is_not_made() {
    let l = lib(
        &(setup_group("hold_rising", "!W", 500.0, 500.0) + &setup_group("hold_rising", "W", 0.1, 0.1)),
        &q_group("", 0.3, 0.02),
    );
    near(timer(&l, "1'b1", "r").whs(), -0.1, "W = 1");
    near(timer(&l, "w", "r").whs(), -500.0, "W free");
}

/// Rule: a check with no condition is the default, off only while a conditional one between the
/// same pins is 1. It stays while that condition is 0 or undecided.
#[test]
fn an_unconditional_check_yields_to_a_true_conditional_one() {
    let l = lib(
        &(setup_group("setup_rising", "", 5.0, 5.0) + &setup_group("setup_rising", "W", 0.1, 0.1)),
        &q_group("", 0.3, 0.02),
    );
    near(d_slack(&timer(&l, "1'b1", "r")), 9.9, "W = 1: the conditional check replaces the default");
    near(d_slack(&timer(&l, "1'b0", "r")), 5.0, "W = 0: the default");
    near(d_slack(&timer(&l, "w", "r")), 5.0, "W free: both, the default is the tighter");
}

/// Rule (`arcEdgesMatch`): the default yields only to a conditional set with an arc to every edge
/// it has. Here the conditional one checks the rise alone, so the default's fall stays.
#[test]
fn a_default_stays_when_the_conditional_check_lacks_an_edge() {
    let l = lib(
        &(setup_group("setup_rising", "", 5.0, 5.0) + &setup_group("setup_rising", "W", 0.1, 0.0)),
        &q_group("", 0.3, 0.02),
    );
    near(d_slack(&timer(&l, "1'b1", "r")), 5.0, "W = 1");
}

/// Rule (the search, and `GraphDelayCalc::findDriverEdgeDelays` at the pin): a conditional delay
/// arc that is off carries no arrival and sets no slew.
#[test]
fn a_delay_arc_whose_condition_is_false_carries_no_arrival_and_no_slew() {
    let l = lib(&setup_group("setup_rising", "", 0.1, 0.1), &(q_group("R", 0.3, 0.02) + &q_group("!R", 2.0, 0.4)));
    let q = |t: &Timer| (t.arrival(t.pin("m/Q").unwrap()), t.slew(t.pin("m/Q").unwrap()));
    let on = q(&timer(&l, "w", "1'b1"));
    near(on.0, 0.3, "R = 1 arrival");
    near(on.1, 0.02, "R = 1 slew");
    let free = q(&timer(&l, "w", "r"));
    near(free.0, 2.0, "R free arrival");
    near(free.1, 0.4, "R free slew");
}

/// A swap to a cell that states a condition the old one does not is timed as a fresh build is.
#[test]
fn a_swap_re_reads_the_conditions() {
    let l = lib(&setup_group("setup_rising", "", 0.1, 0.1), &q_group("", 0.3, 0.02))
        .replacen("when : \"W & R\";", "when : \"!W & R\";", 1)
        .replacen("values (\"0.2\")", "values (\"500\")", 2);
    let mut t = timer(&l, "1'b1", "r");
    near(d_slack(&t), 9.9, "before");
    assert!(t.resize("m", "MEM_W9"));
    t.update().unwrap();
    assert!(t.wns() > 0.0, "the new cell's only check is off with W = 1: {}", t.wns());
}
