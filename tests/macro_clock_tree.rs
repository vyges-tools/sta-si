// SPDX-License-Identifier: Apache-2.0
//! A macro's own clock-tree delay (`min_` / `max_clock_tree_path`) on an ideal clock.
//!
//! A macro is characterized with a clock tree inside, so its clock-to-Q and its checks include that
//! tree's delay. An ideal clock has no tree delay anywhere else, so the reference takes the macro's
//! out again: of clock-to-Q at launch (`PathVisitor::visitFromPath`) and of the required time at
//! capture (`PathEndCheck::requiredTimeNoCrpr`). On a propagated clock it stays. Left in, it made a
//! hold violation at a memory's data pins that is not there.
use vyges_sta_si::job::StaJob;
use vyges_sta_si::sta::Timer;
use vyges_sta_si::{liberty::Lib, netlist};

/// Tree delay 0.2 (min) / 0.25 (max); clock-to-Q 0.6; setup 0.1; hold 0.3.
fn lib(macro_attr: &str) -> String {
    let t = |k: &str, v: f64| format!("{k} (t) {{ values (\"{v}, {v}\", \"{v}, {v}\"); }}");
    let tree = |kind: &str, v: f64| {
        format!("timing () {{ timing_type : {kind}; timing_sense : positive_unate; cell_rise (scalar) {{ values (\"{v}\"); }} cell_fall (scalar) {{ values (\"{v}\"); }} }}")
    };
    let check = |kind: &str, v: f64| {
        format!("timing () {{ related_pin : \"CK\"; timing_type : {kind}; rise_constraint (scalar) {{ values (\"{v}\"); }} fall_constraint (scalar) {{ values (\"{v}\"); }} }}")
    };
    format!(
        r#"library (w) {{ time_unit : "1ns"; capacitive_load_unit (1, pf);
  lu_table_template (t) {{ variable_1 : input_net_transition; variable_2 : total_output_net_capacitance; index_1 ("0.01, 1"); index_2 ("0.001, 1"); }}
  cell (MEM) {{ area : 1; {macro_attr} ff (IQ, IQN) {{ clocked_on : "CK"; next_state : "D"; }}
  pin (CK) {{ direction : input; clock : true; capacitance : 0.001; {} {} }}
  pin (D) {{ direction : input; capacitance : 0.001; {} {} }}
  pin (Q) {{ direction : output; max_capacitance : 1; function : "IQ";
    timing () {{ related_pin : "CK"; timing_type : rising_edge; {} {} {} {} }} }} }} }}"#,
        tree("min_clock_tree_path", 0.2),
        tree("max_clock_tree_path", 0.25),
        check("setup_rising", 0.1),
        check("hold_rising", 0.3),
        t("cell_rise", 0.6),
        t("cell_fall", 0.6),
        t("rise_transition", 0.02),
        t("fall_transition", 0.02),
    )
}

/// (Q's late arrival, D's setup slack, the worst hold slack)
fn times(macro_attr: &str, ideal: bool) -> (f64, f64, f64) {
    let nl = "module k ( clk, d, q ); input clk, d; output q;\n MEM m ( .CK(clk), .D(d), .Q(q) );\nendmodule";
    times_of(&lib(macro_attr), nl, ideal)
}

fn times_of(lib: &str, nl: &str, ideal: bool) -> (f64, f64, f64) {
    let mut job = StaJob::parse(
        "design: k\nnetlist: x\nlib: x\nclock: clk 10.0\ninput_slew: 0.02\noutput_load: 0.001\ninput_delay: 0.0\n",
        ".",
    )
    .unwrap();
    if ideal {
        job.ideal_clocks.insert("clk".into(), [0.0, 0.0]);
    }
    let t = Timer::build(&netlist::parse(nl).unwrap(), &Lib::parse(lib).unwrap(), &job, None).unwrap();
    (t.arrival(t.pin("m/Q").unwrap()), t.slack(t.pin("m/D").unwrap()).unwrap(), t.whs())
}

fn near(got: f64, want: f64, what: &str) {
    assert!((got - want).abs() < 1e-6, "{what}: {got}, want {want}");
}

/// Rule: on an ideal clock a macro's clock-to-Q loses the tree of the path's own analysis (late:
/// 0.25), and the required time loses the tree of the CAPTURE path's: the early one for setup
/// (0.2), the late one for hold (0.25).
#[test]
fn an_ideal_clock_takes_a_macros_tree_out_of_launch_and_checks() {
    let (q, setup, hold) = times("is_macro_cell : true;", true);
    near(q, 0.6 - 0.25, "clock-to-Q");
    near(setup, 10.0 - 0.2 - 0.1, "setup");
    near(hold, 0.0 - (0.3 - 0.25), "hold");
}

/// Rule: the tree is read at the slew the network brings to the pin (`Path::slew`), not at the ideal
/// clock's. The tree here is 0.1 at slew 0 and 0.1 + slew after; the port's slew is 0.02, and a
/// clock buffer in front of the macro drives it at 0.4.
#[test]
fn the_tree_is_read_at_the_networks_own_slew() {
    let buf = r#"cell (BUF) { area : 1; pin (A) { direction : input; capacitance : 0.001; }
  pin (X) { direction : output; max_capacitance : 1; function : "A";
    timing () { related_pin : "A"; timing_sense : positive_unate;
      cell_rise (t) { values ("0.1, 0.1", "0.1, 0.1"); } cell_fall (t) { values ("0.1, 0.1", "0.1, 0.1"); }
      rise_transition (t) { values ("0.4, 0.4", "0.4, 0.4"); } fall_transition (t) { values ("0.4, 0.4", "0.4, 0.4"); } } } }
  cell (MEM)"#;
    let l = lib("is_macro_cell : true;")
        .replace("cell (MEM)", buf)
        .replace("lu_table_template (t)", "lu_table_template (s) { variable_1 : input_net_transition; index_1 (\"0, 1\"); } lu_table_template (t)")
        .replace("(scalar) { values (\"0.2\"); }", "(s) { values (\"0.1, 1.1\"); }")
        .replace("(scalar) { values (\"0.25\"); }", "(s) { values (\"0.1, 1.1\"); }");
    let direct = "module k ( clk, d, q ); input clk, d; output q;\n MEM m ( .CK(clk), .D(d), .Q(q) );\nendmodule";
    let buffered = "module k ( clk, d, q ); input clk, d; output q; wire c;\n BUF b ( .A(clk), .X(c) );\n MEM m ( .CK(c), .D(d), .Q(q) );\nendmodule";
    for (nl, slew, what) in [(direct, 0.02, "from the port"), (buffered, 0.4, "through a buffer")] {
        let (q, setup, hold) = times_of(&l, nl, true);
        near(q, 0.6 - 0.1 - slew, what);
        near(setup, 10.0 - 0.1 - slew - 0.1, what);
        near(hold, 0.1 + slew - 0.3, what);
    }
}

/// Rule: a propagated clock (here the macro is the whole tree) keeps the library's times.
#[test]
fn a_propagated_clock_keeps_it() {
    let (q, setup, hold) = times("is_macro_cell : true;", false);
    near(q, 0.6, "clock-to-Q");
    near(setup, 9.9, "setup");
    near(hold, -0.3, "hold");
}

/// Rule (`LibertyCell::isMacro`): only a cell marked `is_macro_cell` is credited.
#[test]
fn a_cell_not_marked_a_macro_is_not_credited() {
    let (q, setup, hold) = times("", true);
    near(q, 0.6, "clock-to-Q");
    near(setup, 9.9, "setup");
    near(hold, -0.3, "hold");
}
