// SPDX-License-Identifier: Apache-2.0
//! An arc's contamination delay (`retaining_rise` / `retaining_fall`).
//!
//! A memory's output keeps its old value for only part of its access time; the library states when
//! it starts to change in `retaining_*` tables beside `cell_*`. The reference times the MIN analysis
//! with them (`TimingArc::model`) and the MAX with the arc's own. Timed with the access time
//! instead, a hold path out of a memory reads better than it is.
use vyges_sta_si::job::{DriveSpec, StaJob};
use vyges_sta_si::sta::Timer;
use vyges_sta_si::{liberty::Lib, netlist};

/// BUF and BUFR: delay 0.5; BUFR keeps its output for 0.1 + 1 ns/pF of load (slew 0.04). BUFC is
/// BUFR with a current waveform. FF: clock-to-Q 0.3, hold 0.05.
fn lib() -> String {
    let t = |k: &str, a: f64, b: f64| format!("{k} (t) {{ values (\"{a}, {b}\", \"{a}, {b}\"); }} ");
    let own = t("cell_rise", 0.5, 0.5) + &t("cell_fall", 0.5, 0.5) + &t("rise_transition", 0.1, 0.1) + &t("fall_transition", 0.1, 0.1);
    let keep = t("retaining_rise", 0.1, 1.1) + &t("retaining_fall", 0.1, 1.1) + &t("retain_rise_slew", 0.04, 0.04) + &t("retain_fall_slew", 0.04, 0.04);
    let vector = |rf: &str| {
        let v = |s: &str, c: &str| format!("vector (c) {{ reference_time : 0.0; index_1 (\"{s}\"); index_2 (\"{c}\"); index_3 (\"0, 0.2, 0.4, 0.6\"); values (\"0, 0.01, 0.01, 0\"); }} ");
        format!("output_current_{rf} () {{ {} {} {} {} }} ", v("0.01", "0.0"), v("0.01", "1"), v("1", "0.0"), v("1", "1"))
    };
    let buf = |name: &str, extra: &str| {
        format!("cell ({name}) {{ area : 1; pin (A) {{ direction : input; capacitance : 0.001; }} pin (X) {{ direction : output; max_capacitance : 1; function : \"A\"; timing () {{ related_pin : \"A\"; timing_sense : positive_unate; {own} {extra} }} }} }} ")
    };
    format!(
        r#"library (w) {{ time_unit : "1ns"; capacitive_load_unit (1, pf); nom_voltage : 1.0;
  lu_table_template (t) {{ variable_1 : input_net_transition; variable_2 : total_output_net_capacitance; index_1 ("0.01, 1"); index_2 ("0.0, 1"); }}
  output_current_template (c) {{ variable_1 : input_net_transition; variable_2 : total_output_net_capacitance; variable_3 : time; }}
  {} {} {}
  cell (FF) {{ area : 1; ff (IQ, IQN) {{ clocked_on : "CK"; next_state : "D"; }}
    pin (CK) {{ direction : input; clock : true; capacitance : 0.001; }}
    pin (D) {{ direction : input; capacitance : 0.001;
      timing () {{ related_pin : "CK"; timing_type : hold_rising; rise_constraint (scalar) {{ values ("0.05"); }} fall_constraint (scalar) {{ values ("0.05"); }} }} }}
    pin (Q) {{ direction : output; max_capacitance : 1; function : "IQ"; timing () {{ related_pin : "CK"; timing_type : rising_edge; {} {} {} {} }} }} }} }}"#,
        buf("BUF", ""),
        buf("BUFR", &keep),
        buf("BUFC", &(keep.clone() + &vector("rise") + &vector("fall"))),
        t("cell_rise", 0.3, 0.3),
        t("cell_fall", 0.3, 0.3),
        t("rise_transition", 0.02, 0.02),
        t("fall_transition", 0.02, 0.02),
    )
}

fn timer(cell: &str, drive: Option<&str>) -> Timer {
    let nl = format!("module k ( clk, d, q ); input clk, d; output q; wire n, x;\n FF a ( .CK(clk), .D(d), .Q(n) );\n {cell} u ( .A(n), .X(x) );\n FF b ( .CK(clk), .D(x), .Q(q) );\nendmodule");
    let mut job = StaJob::parse("design: k\nnetlist: x\nlib: x\nclock: clk 10.0\ninput_slew: 0.02\noutput_load: 0.001\ninput_delay: 0.0\n", ".").unwrap();
    if let Some(c) = drive {
        job.driving_cells.push(("d".into(), DriveSpec { cell: c.into(), from_pin: None, pin: None, input_transition: [0.01; 2] }));
    }
    Timer::build(&netlist::parse(&nl).unwrap(), &Lib::parse(&lib()).unwrap(), &job, None).unwrap()
}

/// (early, late) arrival at a pin
fn at(t: &Timer, pin: &str) -> (f64, f64) {
    let p = t.pin(pin).unwrap();
    (t.arrival_min(p), t.arrival(p))
}

fn near(got: (f64, f64), want: (f64, f64), what: &str) {
    assert!((got.0 - want.0).abs() < 1e-6 && (got.1 - want.1).abs() < 1e-6, "{what}: {got:?}, want {want:?}");
}

/// The load is one 0.001 pF pin: the retained delay is 0.101.
#[test]
fn the_early_analysis_takes_the_retaining_delay() {
    near(at(&timer("BUF", None), "u/X"), (0.8, 0.8), "no retaining table");
    near(at(&timer("BUFR", None), "u/X"), (0.401, 0.8), "the early arrival alone");
}

#[test]
fn the_retaining_table_is_used_even_where_the_arc_has_current_waveforms() {
    let (early, late) = at(&timer("BUFC", None), "u/X");
    assert!((early - 0.401).abs() < 1e-6, "{early}");
    assert!((late - 0.8).abs() > 1e-3, "the late analysis is timed from the waveforms: {late}");
}

/// Both update paths, the swap's own and a full build, give the same times.
#[test]
fn a_swap_takes_the_new_cells_retaining_delay() {
    for (from, to) in [("BUF", "BUFR"), ("BUFR", "BUF"), ("BUF", "BUFC")] {
        let mut t = timer(from, None);
        assert!(t.resize("u", to));
        t.update().unwrap();
        let want = timer(to, None);
        near(at(&t, "u/X"), at(&want, "u/X"), &format!("{from} -> {to}"));
        assert!((t.whs() - want.whs()).abs() < 1e-9, "{from} -> {to}");
    }
}

/// A driving cell adds its load-dependent delay to the port's loads: none of BUF's 0.5 depends on
/// the load, 0.001 of BUFR's retained delay does.
#[test]
fn a_driving_cell_takes_its_retaining_delay() {
    near(at(&timer("BUF", Some("BUF")), "a/D"), (0.0, 0.0), "BUF");
    near(at(&timer("BUF", Some("BUFR")), "a/D"), (0.001, 0.0), "BUFR");
}
