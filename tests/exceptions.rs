// Timing exceptions: false_path drops a path from analysis; multicycle moves the
// capture edge out. A reg→reg path that violates at a tight 1-cycle period either
// disappears (false path) or meets (multicycle 2).
use vyges_sta_si::engine::analyze_inputs;
use vyges_sta_si::job::{ExcKind, Exception, StaJob};

const LIB: &str = r#"
library (ex) {
  lu_table_template (s) { variable_1 : related_pin_transition; variable_2 : constrained_pin_transition; }
  lu_table_template (t) { variable_1 : input_net_transition; variable_2 : total_output_net_capacitance; }
  cell (INV) {
    pin (A) { direction : input; capacitance : 0.0015; }
    pin (Y) {
      direction : output;
      timing () {
        related_pin : "A";
        cell_rise (t)       { index_1 ("0.01, 0.08"); index_2 ("0.001, 0.01"); values ( "0.08, 0.20", "0.12, 0.28" ); }
        cell_fall (t)       { index_1 ("0.01, 0.08"); index_2 ("0.001, 0.01"); values ( "0.07, 0.18", "0.11, 0.26" ); }
        rise_transition (t) { index_1 ("0.01, 0.08"); index_2 ("0.001, 0.01"); values ( "0.03, 0.09", "0.04, 0.11" ); }
        fall_transition (t) { index_1 ("0.01, 0.08"); index_2 ("0.001, 0.01"); values ( "0.03, 0.08", "0.04, 0.10" ); }
      }
    }
  }
  cell (DFF) {
    ff (IQ, IQN) { clocked_on : "CK"; next_state : "D"; }
    pin (CK) { direction : input; clock : true; capacitance : 0.001; }
    pin (D) {
      direction : input;
      capacitance : 0.001;
      timing () {
        related_pin : "CK";
        timing_type : setup_rising;
        rise_constraint (s) { index_1 ("0.01"); index_2 ("0.01"); values ( "0.05" ); }
        fall_constraint (s) { index_1 ("0.01"); index_2 ("0.01"); values ( "0.05" ); }
      }
    }
    pin (Q) {
      direction : output;
      timing () {
        related_pin : "CK";
        timing_type : rising_edge;
        cell_rise (t)       { index_1 ("0.01, 0.08"); index_2 ("0.001, 0.01"); values ( "0.10, 0.22", "0.14, 0.30" ); }
        cell_fall (t)       { index_1 ("0.01, 0.08"); index_2 ("0.001, 0.01"); values ( "0.10, 0.22", "0.14, 0.30" ); }
        rise_transition (t) { index_1 ("0.01, 0.08"); index_2 ("0.001, 0.01"); values ( "0.03, 0.09", "0.04, 0.11" ); }
        fall_transition (t) { index_1 ("0.01, 0.08"); index_2 ("0.001, 0.01"); values ( "0.03, 0.09", "0.04, 0.11" ); }
      }
    }
  }
}
"#;

// din -> r1 -> g1 -> r2 -> dout ; the reg→reg r1->r2 is the tight path
const NL: &str = "module ex ( clk, din, dout ); input clk, din; output dout; wire q1, n1;\n\
                  DFF r1 ( .CK(clk), .D(din), .Q(q1) );\n\
                  INV g1 ( .A(q1),   .Y(n1) );\n\
                  DFF r2 ( .CK(clk), .D(n1),  .Q(dout) );\n\
                  endmodule";

fn job(exceptions: Vec<Exception>) -> StaJob {
    StaJob {
        rc_model: "elmore".into(),
        input_delay_declared: true,
        design: "ex".into(),
        netlist: "x".into(),
        libs: vec!["x".into()],
        spef: None,
        spef_more: Vec::new(),
        clock_port: "clk".into(),
        period_ns: 0.25, // tight: the reg→reg path violates at 1 cycle
        clocks: vec![],
        input_slew: 0.02,
        input_slews: Vec::new(),
        output_load: 0.005,
        late_derate: 1.0,
        early_derate: 1.0,
        pocv_sigma: 0.0,
        pocv_n: 3.0,
        aocv_late: vec![],
        aocv_early: vec![],
        miller: 2.0,
        xtalk_window: 0.0,
        scenarios: vec![],
        exceptions,
        async_groups: Vec::new(),
        path_delays: Vec::new(),
        clock_groups: vec![],
        ideal_clocks: Default::default(),
        clock_waveforms: Default::default(),
        driving_cells: Default::default(),
        crpr: true,
        pba: false,
        input_delay: 0.0,
        output_delay: 0.0,
        output_delay_declared: false,
        unconstrained_outputs: false,
        io_input_delays: vec![],
        io_output_delays: vec![],
        io_input_all_but: vec![],
        io_output_all_but: vec![],
        case_values: Vec::new(),
        disabled_timing: Vec::new(),
        data_check_cmds: Vec::new(),
        max_time_borrow: Vec::new(),
        setup_uncertainty: 0.0,
        hold_uncertainty: 0.0,
        clock_uncertainty: Vec::new(),
        sdc: None,
        metadata: None,
        base_dir: String::new(),
    }
}

fn exc(kind: ExcKind, from: &str, to: &str) -> Exception {
    Exception {
        kind,
        from: vec![from.into()],
        to: vec![to.into()],
        ..Default::default()
    }
}

#[test]
fn false_path_drops_the_violating_endpoint() {
    let base = analyze_inputs(NL, LIB, &job(vec![])).unwrap();
    // at 0.25 ns the reg→reg path violates and is the worst endpoint
    assert_eq!(
        base.worst_endpoint, "r2/D",
        "base worst {}",
        base.worst_endpoint
    );
    assert!(base.wns < 0.0, "base should violate, wns={}", base.wns);

    let fp = analyze_inputs(NL, LIB, &job(vec![exc(ExcKind::FalsePath, "r1", "r2")])).unwrap();
    // r2/D is excluded -> it's no longer the worst, and timing now meets
    assert_ne!(fp.worst_endpoint, "r2/D", "false path should drop r2/D");
    assert!(
        fp.wns > 0.0,
        "with r1->r2 false, design meets: wns={}",
        fp.wns
    );
    assert_eq!(fp.endpoints, base.endpoints - 1, "one fewer setup endpoint");
}

#[test]
fn multicycle_relaxes_the_path() {
    let base = analyze_inputs(NL, LIB, &job(vec![])).unwrap();
    assert!(
        base.wns < 0.0 && base.worst_endpoint == "r2/D",
        "base violates at r2/D"
    );
    let mc = analyze_inputs(NL, LIB, &job(vec![exc(ExcKind::Multicycle(2), "r1", "r2")])).unwrap();
    // a 2-cycle path gets one extra period of capture window -> r2/D meets and is
    // no longer the binding endpoint, so the design meets.
    assert!(mc.wns > 0.0, "2-cycle path meets: wns={}", mc.wns);
    assert_ne!(
        mc.worst_endpoint, "r2/D",
        "multicycle should relax r2/D off the critical path"
    );
}

/// A `set_false_path` over a list of objects must cut **every** member.
///
/// This is the failure that motivated making the endpoints sets: keeping only the first left
/// the rest of the bus timed against the SDC's explicit statement, and it fails in the worst
/// direction — the tool reports violations on paths the design has declared unreal.
#[test]
fn an_exception_over_a_list_covers_every_member() {
    use vyges_sta_si::sdc::Sdc;
    let sdc = Sdc::parse(
        "create_clock -name clk -period 10 [get_ports clk]\n\
         set_false_path -from [list [get_ports {a[0]}] [get_ports {a[1]}] [get_ports {a[2]}]] \
         -to [get_ports {out}]\n",
    )
    .unwrap();
    let e = &sdc.exceptions[0];
    assert_eq!(e.from.len(), 3, "all three members parsed: {:?}", e.from);
    for m in ["a[0]", "a[1]", "a[2]"] {
        assert!(
            e.covers(m, "out"),
            "{m} must be cut, not just the first member"
        );
    }
    assert!(
        !e.covers("b[0]", "out"),
        "an object not named must not be cut"
    );
    assert!(
        !e.covers("a[0]", "elsewhere"),
        "the -to side still constrains"
    );
}

/// The wildcard behaviour the engine has always relied on must survive the change.
#[test]
fn a_missing_side_still_means_any() {
    use vyges_sta_si::sdc::Sdc;
    let sdc = Sdc::parse(
        "create_clock -name clk -period 10 [get_ports clk]\n\
         set_false_path -from [get_ports {a}]\n",
    )
    .unwrap();
    let e = &sdc.exceptions[0];
    assert!(e.covers("a", "anything at all"), "-to absent means any");
    assert!(!e.covers("b", "anything at all"), "-from still constrains");
}

// A FLATTENED NETLIST PUTS THE HIERARCHY IN THE INSTANCE NAME. Synthesis writes `core/r1` as
// an escaped identifier, and an SDC names the same object the same way. Everything downstream
// then has to split `core/r1/D` at the LAST separator to get back the instance — splitting at
// the first yields `core`, which matches no exception and no clock, so the constraint silently
// does not apply and the path stays timed.
const NL_HIER: &str = "module ex ( clk, din, dout ); input clk, din; output dout; wire q1, n1;\n\
                       DFF \\core/r1 ( .CK(clk), .D(din), .Q(q1) );\n\
                       INV \\core/g1 ( .A(q1),   .Y(n1) );\n\
                       DFF \\core/r2 ( .CK(clk), .D(n1),  .Q(dout) );\n\
                       endmodule";

#[test]
fn an_exception_applies_to_a_hierarchical_instance_name() {
    let base = analyze_inputs(NL_HIER, LIB, &job(vec![])).unwrap();
    assert_eq!(
        base.worst_endpoint, "core/r2/D",
        "base worst {}",
        base.worst_endpoint
    );
    assert!(base.wns < 0.0, "base should violate, wns={}", base.wns);

    let fp = analyze_inputs(
        NL_HIER,
        LIB,
        &job(vec![exc(ExcKind::FalsePath, "core/r1", "core/r2")]),
    )
    .unwrap();
    assert_ne!(
        fp.worst_endpoint, "core/r2/D",
        "the false path must drop core/r2/D"
    );
    assert!(
        fp.wns > 0.0,
        "with core/r1 -> core/r2 false, the design meets: wns={}",
        fp.wns
    );
    assert_eq!(fp.endpoints, base.endpoints - 1, "one fewer setup endpoint");
}

// Two clocks: r1 (clock a) -> r2 (clock b) -> r3 (clock a). Exceptions naming CLOCKS.
const NL_2CK: &str = "module ex ( ca, cb, din, dout ); input ca, cb, din; output dout; wire q1, n1, q2, n2;\n\
                      DFF r1 ( .CK(ca), .D(din), .Q(q1) );\n\
                      INV g1 ( .A(q1), .Y(n1) );\n\
                      DFF r2 ( .CK(cb), .D(n1), .Q(q2) );\n\
                      INV g2 ( .A(q2), .Y(n2) );\n\
                      DFF r3 ( .CK(ca), .D(n2), .Q(dout) );\n\
                      endmodule";

/// (setup, hold) worst slack of each capture clock's path group, from the report.
fn group_slacks(cmds: &str) -> std::collections::BTreeMap<(String, bool), f64> {
    let sdc = vyges_sta_si::sdc::Sdc::parse(&format!(
        "create_clock -name a -period 0.25 [get_ports ca]\ncreate_clock -name b -period 0.25 [get_ports cb]\n{cmds}"
    ))
    .unwrap();
    let mut j = job(vec![]);
    vyges_sta_si::job::merge_sdc_into(&sdc, &mut j);
    // register to register only: `din` starts no path and `dout` ends none
    j.input_delay_declared = false;
    j.unconstrained_outputs = true;
    // the fixture's register with a hold check as well
    let hold = "      capacitance : 0.001;\n      timing () {\n        related_pin : \"CK\";\n        timing_type : hold_rising;\n        \
                rise_constraint (s) { index_1 (\"0.01\"); index_2 (\"0.01\"); values ( \"0.02\" ); }\n        \
                fall_constraint (s) { index_1 (\"0.01\"); index_2 (\"0.01\"); values ( \"0.02\" ); }\n      }\n";
    let lib = LIB.replacen("      capacitance : 0.001;\n", hold, 1);
    let rep = analyze_inputs(NL_2CK, &lib, &j).unwrap();
    rep.check_paths.iter().map(|p| ((p.group.clone(), p.max), p.slack)).collect()
}

/// Reference rule (`ExceptionTo::matches` with a clock edge; `Sdc::exceptionFromStates` with the
/// launching clock): `-from [get_clocks a] -to [get_clocks b]` cuts the a->b check, setup and
/// hold, and leaves b->a timed. Matched on names it never applied (no register is named `a`).
#[test]
fn a_clock_to_clock_false_path_cuts_that_crossing_only() {
    let base = group_slacks("");
    let fp = group_slacks("set_false_path -from [get_clocks a] -to [get_clocks b]\n");
    assert!(base.contains_key(&("b".into(), true)) && base.contains_key(&("b".into(), false)), "{base:?}");
    assert!(!fp.contains_key(&("b".into(), true)) && !fp.contains_key(&("b".into(), false)), "a->b cut: {fp:?}");
    assert_eq!(fp.get(&("a".into(), true)), base.get(&("a".into(), true)), "b->a still timed");
    // the other direction, and a bare name read as the clock it names
    let rev = group_slacks("set_false_path -from b -to a\n");
    assert!(!rev.contains_key(&("a".into(), true)) && rev.contains_key(&("b".into(), true)), "{rev:?}");
}

/// Reference rule (`checkSetupMcpAdjustment`, `findHoldMcps`): `set_multicycle_path 2 -from
/// [get_clocks a]` moves the a-launched setup check one period out and its hold check with it;
/// `-hold 1` beside a `-setup 2` brings the hold check back. Measured on sky130 with the same
/// shape: setup +1 period, hold -1 period, then hold unchanged.
#[test]
fn a_clock_multicycle_moves_setup_and_hold() {
    let p = 0.25;
    let base = group_slacks("");
    let mc = group_slacks("set_multicycle_path 2 -from [get_clocks a]\n");
    let d = |m: &std::collections::BTreeMap<(String, bool), f64>, g: &str, max: bool| m[&(g.to_string(), max)] - base[&(g.to_string(), max)];
    assert!((d(&mc, "b", true) - p).abs() < 1e-9, "setup +1 period: {mc:?}");
    assert!((d(&mc, "b", false) + p).abs() < 1e-9, "hold -1 period: {mc:?}");
    assert!(d(&mc, "a", true).abs() < 1e-9 && d(&mc, "a", false).abs() < 1e-9, "b-launched untouched: {mc:?}");
    let pair = group_slacks("set_multicycle_path 2 -setup -to [get_clocks a]\nset_multicycle_path 1 -hold -to [get_clocks a]\n");
    assert!((d(&pair, "a", true) - p).abs() < 1e-9 && d(&pair, "a", false).abs() < 1e-9, "{pair:?}");
    // mixed: a clock and a register on one side
    let mixed = group_slacks("set_false_path -hold -from [list [get_clocks b] [get_cells r9]] -to [get_cells r3]\n");
    assert!(!mixed.contains_key(&("a".into(), false)) && mixed.contains_key(&("a".into(), true)), "{mixed:?}");
}

/// Reference rule (an exception's pin side matches the path's startpoint pin and endpoint pin,
/// `Sdc::exceptionFromStates` / `ExceptionTo::matches`): `-from [get_ports din]` cuts the input
/// path, and `-to [get_ports dout]` reaches the output's SETUP check as well as its hold check.
/// Measured on sky130 (two clocks, one input and one output delay): both cut, as the reference
/// cuts them; before, the input side matched no path and the output's setup check ignored every
/// exception.
#[test]
fn port_starts_and_output_ends_take_exceptions() {
    let rep = |cmds: &str| {
        let sdc = vyges_sta_si::sdc::Sdc::parse(&format!(
            "create_clock -name a -period 0.25 [get_ports ca]\ncreate_clock -name b -period 0.25 [get_ports cb]\n\
             set_input_delay 0.02 -clock a [get_ports din]\nset_output_delay 0.2 -clock a [get_ports dout]\n{cmds}"
        ))
        .unwrap();
        let mut j = job(vec![]);
        vyges_sta_si::job::merge_sdc_into(&sdc, &mut j);
        analyze_inputs(NL_2CK, LIB, &j).unwrap()
    };
    let base = rep("");
    let ends = |r: &vyges_sta_si::sta::TimingReport| r.check_paths.iter().filter(|p| p.max).map(|p| p.endpoint.clone()).collect::<Vec<_>>();
    assert!(ends(&base).contains(&"dout".to_string()), "{:?}", ends(&base));
    let cut_out = rep("set_false_path -to [get_ports dout]\n");
    assert_eq!(cut_out.endpoints, base.endpoints - 1, "dout's setup check cut");
    assert!(!ends(&cut_out).contains(&"dout".to_string()));
    let cut_in = rep("set_false_path -from [get_ports din]\n");
    assert_eq!(cut_in.endpoints, base.endpoints - 1, "r1/D's only path is from din");
    // dout is group a's worst setup end; two cycles relax it by one period, and r3 takes over
    let mc = rep("set_multicycle_path 2 -to [get_ports dout]\n");
    let group_a = |r: &vyges_sta_si::sta::TimingReport| r.check_paths.iter().find(|p| p.max && p.group == "a").map(|p| (p.endpoint.clone(), p.slack)).unwrap();
    assert_eq!(group_a(&base).0, "dout");
    assert_eq!(group_a(&mc).0, "r3");
    assert!(group_a(&mc).1 > group_a(&base).1);
}

/// I/O delays keep their own clock and edge (reference: `seedInputDelayArrival` launches from
/// the delay's clock edge; `PathEndOutputDelay` captures on the delay's clock edge). Measured on
/// sky130 against the reference: `-clock b` (period 2) on the output reports it in path group b;
/// `-clock_fall` on the output halves its setup window; an output delay pair on the rising and
/// (`-add_delay`) falling edge checks the tighter.
#[test]
fn io_delays_keep_their_clock_and_edge() {
    let run = |io: &str| {
        let sdc = vyges_sta_si::sdc::Sdc::parse(&format!(
            "create_clock -name a -period 1 [get_ports ca]\ncreate_clock -name b -period 2 [get_ports cb]\n{io}"
        ))
        .unwrap();
        let mut j = job(vec![]);
        vyges_sta_si::job::merge_sdc_into(&sdc, &mut j);
        let rep = analyze_inputs(NL_2CK, LIB, &j).unwrap();
        rep.check_paths.iter().find(|p| p.max && p.endpoint == "dout").map(|p| (p.group.clone(), p.slack))
    };
    let base = run("set_output_delay 0.6 -clock a [get_ports dout]\n").unwrap();
    assert_eq!(base.0, "a");
    let on_b = run("set_output_delay 0.6 -clock b [get_ports dout]\n").unwrap();
    assert_eq!(on_b.0, "b", "reported in its own clock's group");
    let fall = run("set_output_delay 0.6 -clock a -clock_fall [get_ports dout]\n").unwrap();
    assert!((base.1 - fall.1 - 0.5).abs() < 1e-9, "captured half a period earlier: {base:?} {fall:?}");
    let ddr = run("set_output_delay 0.6 -clock a [get_ports dout]\nset_output_delay 0.2 -clock a -clock_fall -add_delay [get_ports dout]\n").unwrap();
    assert!((base.1 - ddr.1 - 0.1).abs() < 1e-9, "the falling edge's 0.5 - 0.2 is the tighter: {ddr:?}");
}

/// Reference rule: an input delay launches from ITS clock (`seedInputDelayArrival` tags the
/// arrival with the delay's clock edge), so an exception naming that clock (`-from [get_clocks b]`)
/// matches the input's paths too, not only the registers clocked by b. Here din's delay is on b,
/// the second clock: the false path cuts din -> r1/D as well as r2 -> r3/D. Taken against the
/// primary clock instead, din's path would survive and only r3/D would go. Measured on the
/// reference at its pin with the same netlist in ASAP7 cells: three setup ends (r1/D and r3/D in
/// group a, r2/D in b), and with the false path only r2/D.
#[test]
fn an_input_delay_launches_from_its_own_clock() {
    let run = |cmds: &str| {
        let sdc = vyges_sta_si::sdc::Sdc::parse(&format!(
            "create_clock -name a -period 1 [get_ports ca]\ncreate_clock -name b -period 2 [get_ports cb]\n\
             set_input_delay 0.1 -clock b [get_ports din]\n{cmds}"
        ))
        .unwrap();
        let mut j = job(vec![]);
        vyges_sta_si::job::merge_sdc_into(&sdc, &mut j);
        analyze_inputs(NL_2CK, LIB, &j).unwrap()
    };
    let base = run("");
    let cut = run("set_false_path -from [get_clocks b]\n");
    assert_eq!(cut.endpoints, base.endpoints - 2, "r1/D (from din, on b) and r3/D (from r2, on b) are cut: {} -> {}", base.endpoints, cut.endpoints);
}

/// Reference rule (a false path drops the path, `Search` tags it out; an endpoint no other path
/// reaches has no check, `VisitPathEnds`): with a launch on each clock edge (here an input delay
/// on the clock's fall) every endpoint is checked once per launching edge. An end whose only path
/// is false-pathed on the rise and which no fall launch reaches is no end at all. It used to be
/// scored with the merged arrival against the merged required time: the cut path came back as
/// the design's worst slack (measured on CoralNPU: -270 ps from a false-pathed input, where the
/// reference's worst is -136 ps).
#[test]
fn a_false_path_end_no_other_launch_reaches_is_no_end() {
    let nl = "module ex ( ca, din, dfall, y, z ); input ca, din, dfall; output y, z; wire n1, n2;\n\
              INV g1 ( .A(din), .Y(n1) );\n\
              DFF r1 ( .CK(ca), .D(n1), .Q(y) );\n\
              INV g2 ( .A(dfall), .Y(n2) );\n\
              DFF r2 ( .CK(ca), .D(n2), .Q(z) );\n\
              endmodule";
    let rep = |cmds: &str| {
        let sdc = vyges_sta_si::sdc::Sdc::parse(&format!(
            "create_clock -name a -period 0.5 [get_ports ca]\n\
             set_input_delay 0.45 -clock a [get_ports din]\nset_input_delay 0.1 -clock a -clock_fall [get_ports dfall]\n{cmds}"
        ))
        .unwrap();
        let mut j = job(vec![]);
        vyges_sta_si::job::merge_sdc_into(&sdc, &mut j);
        analyze_inputs(nl, LIB, &j).unwrap()
    };
    let base = rep("");
    assert!(base.wns < 0.0, "din's path violates: {}", base.wns);
    let cut = rep("set_false_path -from [get_ports din]\n");
    assert_eq!(cut.endpoints, base.endpoints - 1, "r1/D's only path is from din");
    assert!(cut.wns > 0.0, "the cut path is not the worst slack: {}", cut.wns);
}
