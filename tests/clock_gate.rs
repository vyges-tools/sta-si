// SPDX-License-Identifier: Apache-2.0
//! The clock through an integrated clock gate, and the paths that leave an ideal clock's network.
//!
//! Reference rules (OpenSTA):
//! * the clock passes every arc but a register's clock-to-output (`ClkTreeSearchPred::searchThru`,
//!   `PathVisitor::visitFromPath`): a gate's clock pin has checks of its own and passes the clock
//!   on all the same;
//! * an ideal clock's network keeps its own delays and slews. The ideal ones are put in where a
//!   register uses its clock: at launch (`Search::clkPathArrival`, `GraphDelayCalc::edgeFromSlew`)
//!   and in a check (`PathEnd::checkTgtClkDelay`, `GraphDelayCalc::checkEdgeClkSlew`). A path that
//!   leaves the network as data has the delay it came through.
mod common;

use common::{check_edit, Served};
use vyges_sta_si::job::StaJob;
use vyges_sta_si::sta::{Move, Timer};
use vyges_sta_si::{liberty::Lib, netlist, sdf};

/// Every delay and output slew follows the input slew `s`: the buffer 0.1 + s with slew 0.3, the
/// gate 0.2 + s with slew 0.4, the register's clock-to-Q 0.5 + s with slew 0.02. Setup is 0.1 + the
/// clock slew, hold 0.01 + the clock slew. DFF2 is the register with a clock-to-Q of 0.7 + s.
fn lib() -> String {
    let by_slew = |k: &str, v: f64| format!("{k} (s) {{ values (\"{v}, {}\"); }}", v + 1.0);
    let flat = |k: &str, v: f64| format!("{k} (s) {{ values (\"{v}, {v}\"); }}");
    let arc = |pin: &str, kind: &str, d: f64, slew: f64| {
        format!(
            "timing () {{ related_pin : \"{pin}\"; {kind} {} {} {} {} }}",
            by_slew("cell_rise", d),
            by_slew("cell_fall", d),
            flat("rise_transition", slew),
            flat("fall_transition", slew)
        )
    };
    let check = |kind: &str, v: f64| {
        format!(
            "timing () {{ related_pin : \"CK\"; timing_type : {kind}; {} {} }}",
            by_slew("rise_constraint", v).replace("(s)", "(c)"),
            by_slew("fall_constraint", v).replace("(s)", "(c)")
        )
    };
    let checks = format!("{} {}", check("setup_rising", 0.1), check("hold_rising", 0.01));
    let dff = |name: &str, c2q: f64| {
        format!(
            r#"cell ({name}) {{ ff (IQ, IQN) {{ clocked_on : "CK"; next_state : "D"; }}
    pin (CK) {{ direction : input; clock : true; capacitance : 0.001; }}
    pin (D) {{ direction : input; capacitance : 0.001; {checks} }}
    pin (Q) {{ direction : output; function : "IQ"; {} }} }}"#,
            arc("CK", "timing_type : rising_edge;", c2q, 0.02)
        )
    };
    format!(
        r#"library (g) {{ time_unit : "1ns"; capacitive_load_unit (1, pf);
  lu_table_template (s) {{ variable_1 : input_net_transition; index_1 ("0, 1"); }}
  lu_table_template (c) {{ variable_1 : related_pin_transition; index_1 ("0, 1"); }}
  cell (BUF) {{ pin (A) {{ direction : input; capacitance : 0.001; }}
    pin (Y) {{ direction : output; function : "A"; {} }} }}
  cell (GATE) {{ clock_gating_integrated_cell : "latch_posedge";
    statetable ("CK E", "L") {{ table : "L L : - : L, L H : - : H, H - : - : N"; }}
    pin (L) {{ direction : internal; internal_node : "L"; }}
    pin (CK) {{ direction : input; clock : true; capacitance : 0.001; }}
    pin (E) {{ direction : input; capacitance : 0.001; {checks} }}
    pin (Y) {{ direction : output; state_function : "CK*L"; {} }} }}
  {} {} }}"#,
        arc("A", "timing_sense : positive_unate;", 0.1, 0.3),
        arc("CK", "timing_sense : positive_unate; timing_type : combinational;", 0.2, 0.4),
        dff("DFF", 0.5),
        dff("DFF2", 0.7),
    )
}

/// clk -> buffer -> gate -> register b, whose D register a launches; c is on the buffer, behind b.
/// The gated clock also leaves as data: through a buffer to `cko`, and into register e's D.
const NET: &str = "module t ( clk, d, en, q, cko, o ); input clk, d, en; output q, cko, o;
 wire ck1, gck, qa, qb;
 BUF b0 ( .A(clk), .Y(ck1) );
 GATE g ( .CK(ck1), .E(en), .Y(gck) );
 DFF a ( .CK(clk), .D(d), .Q(qa) );
 DFF b ( .CK(gck), .D(qa), .Q(qb) );
 DFF c ( .CK(ck1), .D(qb), .Q(q) );
 BUF b1 ( .A(gck), .Y(cko) );
 DFF e ( .CK(clk), .D(gck), .Q(o) );
endmodule";

/// The clock's transition where it is ideal.
const CK_SLEW: f64 = 0.05;
/// The slew of every input port.
const IN: f64 = 0.02;

fn timer(ideal: bool) -> Timer {
    Timer::build(&netlist::parse(NET).unwrap(), &Lib::parse(&lib()).unwrap(), &job(ideal, ""), None).unwrap()
}

fn job(ideal: bool, more: &str) -> StaJob {
    let base = "design: t\nnetlist: x\nlib: x\nclock: clk 10.0\ninput_slew: 0.02\noutput_load: 0.0\ninput_delay: 0.0\noutput_delay: 0.0\n";
    let mut job = StaJob::parse(&format!("{base}{more}"), ".").unwrap();
    if ideal {
        job.ideal_clocks.insert("clk".into(), [CK_SLEW, CK_SLEW]);
    }
    job
}

/// One register behind the buffer and the gate, on the ideal clock, its output the worst end.
const ONE: &str = "module o ( clk, d, en, q ); input clk, d, en; output q; wire ck1, gck;
 BUF b0 ( .A(clk), .Y(ck1) );
 GATE g ( .CK(ck1), .E(en), .Y(gck) );
 DFF b ( .CK(gck), .D(d), .Q(q) );
endmodule";

fn one(more: &str) -> Timer {
    Timer::build(&netlist::parse(ONE).unwrap(), &Lib::parse(&lib()).unwrap(), &job(true, more), None).unwrap()
}

fn near(got: Option<f64>, want: f64, what: &str) {
    let got = got.unwrap_or_else(|| panic!("{what}: no check"));
    assert!((got - want).abs() < 1e-6, "{what}: {got}, want {want}");
}

/// The gated clock's arrival at the gate's output, through the network: the buffer, then the gate.
const GATED: f64 = (0.1 + IN) + (0.2 + 0.3);

#[test]
fn a_register_behind_a_gate_on_an_ideal_clock_is_checked_at_the_clocks_own_time() {
    let t = timer(true);
    let s = |p: &str| t.slack(t.pin(p).unwrap());
    let c2q = 0.5 + CK_SLEW;
    let setup = 0.1 + CK_SLEW;
    near(s("b/D"), 10.0 - setup - c2q, "behind the gate");
    near(s("c/D"), 10.0 - setup - c2q, "launched behind the gate");
    near(s("g/E"), 10.0 - setup, "the gate's own enable");
}

#[test]
fn on_a_propagated_clock_it_is_checked_at_the_gated_clocks_arrival() {
    let t = timer(false);
    let s = |p: &str| t.slack(t.pin(p).unwrap());
    // a launches at the port, b captures behind buffer and gate at the gate's slew
    near(s("b/D"), 10.0 + GATED - (0.1 + 0.4) - (0.5 + IN), "behind the gate");
    near(s("c/D"), 10.0 + (0.1 + IN) - (0.1 + 0.3) - (GATED + 0.5 + 0.4), "launched behind the gate");
}

/// The falling edge, half a period later, is the late one; the network's delay is on it whether or
/// not the clock is ideal.
#[test]
fn a_clock_used_as_data_has_the_delay_of_the_network_it_came_through() {
    for ideal in [true, false] {
        let t = timer(ideal);
        near(t.slack(t.pin("cko").unwrap()), 10.0 - 5.0 - GATED - (0.1 + 0.4), "off chip");
        let ck = if ideal { CK_SLEW } else { IN };
        near(t.slack(t.pin("e/D").unwrap()), 10.0 - (0.1 + ck) - 5.0 - GATED, "into a register");
    }
}

/// The early side: the rising edge, with the network's own delay. Hold at e: GATED - 0.01 - slew.
#[test]
fn the_worst_hold_counts_the_networks_delay_too() {
    // register a's and the gate's data come from ports at time 0: the worst hold is theirs, so ask
    // for the two ends that are not
    let t = timer(true);
    let ends = t.hold_endpoint_slacks();
    let hold = |p: &str| ends.iter().find(|e| e.0 == t.pin(p).unwrap()).map(|e| e.1);
    near(hold("e/D"), GATED - (0.01 + CK_SLEW), "a clock into a register");
    near(hold("b/D"), 0.5 + CK_SLEW - (0.01 + CK_SLEW), "behind the gate");
}

/// The pins keep the network's own slews; the register uses the clock's.
#[test]
fn the_networks_pins_keep_their_own_slews() {
    let t = timer(true);
    let b = t.pin("b/CK").unwrap();
    near(Some(t.slew_edge(b, true)), 0.4, "the pin's");
    near(Some(t.clock_slew_edge(b, true)), CK_SLEW, "the clock's");
    near(Some(t.arrival(b)), GATED, "the network's arrival");
}

/// The path from the gated register starts at its clock pin, at the clock's own time and slew.
#[test]
fn a_path_is_reported_from_the_clocks_own_time() {
    let t = one("");
    let r = t.report();
    near(Some(r.wns), 10.0 - 0.5 - CK_SLEW, "worst slack");
    let p = r.check_paths.iter().find(|p| p.max && p.endpoint == "q").expect("the path to q");
    near(Some(p.src_network_delay), 0.0, "clock network delay");
    near(Some(p.lines[0].time), 0.0, "at the clock pin");
    near(Some(p.lines[0].slew), CK_SLEW, "the clock's transition");
    near(Some(p.arrival), 0.5 + CK_SLEW, "at q");
    for node in t.worst_path().iter().take_while(|n| !n.label.ends_with("/Q")) {
        near(Some(node.arrival), 0.0, &node.label);
        near(Some(node.slew), CK_SLEW, &node.label);
    }
}

/// A clock that leaves through the gate is launched by no register: its path keeps the network's
/// own arrivals, the gate's clock pin included.
#[test]
fn a_gate_is_not_a_launching_register() {
    let t = timer(true);
    assert_eq!(t.report().worst_endpoint, "cko");
    let at = |p: &str| t.worst_path().iter().find(|n| n.label == p).map(|n| n.arrival);
    near(at("g/CK"), 5.0 + 0.1 + IN, "the gate's clock pin");
    near(at("g/Y"), 5.0 + GATED, "the gate's output");
}

/// An ideal clock has no stages and no variation: only the register's own count.
#[test]
fn an_ideal_clocks_network_adds_no_stage_and_no_variation() {
    let c2q = 0.5 + CK_SLEW;
    near(Some(one("aocv_late: 1:1.0, 2:2.0, 3:3.0\n").wns()), 10.0 - c2q, "stage-based");
    near(Some(one("pocv_sigma: 0.1\n").wns()), 10.0 - c2q * 1.3, "statistical");
}

#[test]
fn path_based_analysis_launches_at_the_clocks_own_time() {
    near(one("pba: true\n").report().pba_wns, 10.0 - 0.5 - CK_SLEW, "path-based");
}

/// The register's clock-to-Q and checks at the clock's transition; the gate's own arc, which is in
/// the network, at its pin's slew (the buffer's 0.3).
#[test]
fn the_sdf_is_written_at_the_slews_the_timer_uses() {
    let (nl, l) = (netlist::parse(ONE).unwrap(), Lib::parse(&lib()).unwrap());
    let out = sdf::emit("o", &nl, &l, None, &one(""));
    let of = |inst: &str| out.split("(CELL").find(|c| c.contains(&format!("(INSTANCE {inst})"))).unwrap().to_string();
    assert!(of("b").contains("(IOPATH CK Q (0.5500"), "{}", of("b"));
    assert!(of("b").contains("(0.1500"), "{}", of("b"));
    assert!(of("g").contains("(IOPATH CK Y (0.5000"), "{}", of("g"));
}

/// The incremental timer launches and reports as the full one does, and keeps the clock's values.
#[test]
fn an_incremental_update_keeps_the_ideal_clock() {
    let l = Lib::parse(&lib()).unwrap();
    let mut t = one("");
    let c = check_edit(&mut t, &job(true, ""), &l, Move::Resize { inst: "b".into(), cell: "DFF2".into() });
    assert_eq!(c.served, Served::Incremental);
    assert!(c.agrees(), "{}", c.mismatches.join("\n"));
    near(Some(t.wns()), 10.0 - 0.7 - CK_SLEW, "worst slack");
    near(t.worst_path().first().map(|n| n.slew), CK_SLEW, "the path's first slew");
    near(Some(t.clock_slew_edge(t.pin("b/CK").unwrap(), true)), CK_SLEW, "the clock's slew");
}
