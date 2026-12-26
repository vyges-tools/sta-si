// CCS-into-RC: effective capacitance. A driver behind a resistive net sees less
// than the total cap (the far cap is shielded by the wire resistance), so its cell
// delay is smaller than with a lumped load. Here a 200 fF far cap sits behind a
// 5 kΩ resistor with the sink at the near node, so the shielding is large.
use vyges_sta_si::job::StaJob;
use vyges_sta_si::liberty::Lib;
use vyges_sta_si::netlist;
use vyges_sta_si::spef::Spef;
use vyges_sta_si::sta::analyze;

// net n1 (u1 -> u2): near cap 2 fF at the driver pin, sink u2/A near the driver via
// a 1 Ω link, and a 200 fF cap on a dangling branch behind a 5 kΩ resistor.
const SPEF_R: &str = r#"
*SPEF "IEEE 1481-1999"
*C_UNIT 1 FF
*R_UNIT 1 OHM
*NAME_MAP
*1 n1
*3 u1
*4 u2
*D_NET *1 202.000000
*CONN
*I *3:Y O
*I *4:A I
*CAP
1 *3:Y 2.000000
2 *1:1 200.000000
*RES
1 *3:Y *4:A 1.000000
2 *3:Y *1:1 5000.000000
*END
"#;

// the same 202 fF all on the driver node, NO resistors -> a purely capacitive load
const SPEF_LUMPED: &str = r#"
*SPEF "IEEE 1481-1999"
*C_UNIT 1 FF
*R_UNIT 1 OHM
*NAME_MAP
*1 n1
*3 u1
*4 u2
*D_NET *1 202.000000
*CONN
*I *3:Y O
*I *4:A I
*CAP
1 *3:Y 202.000000
*END
"#;

const LIB: &str = r#"
library (d) {
  lu_table_template (t) { variable_1 : input_net_transition; variable_2 : total_output_net_capacitance; }
  cell (INV) {
    pin (A) { direction : input; capacitance : 0.0015; }
    pin (Y) {
      direction : output;
      timing () {
        related_pin : "A";
        cell_rise (t)       { index_1 ("0.01, 0.08"); index_2 ("0.001, 0.20"); values ( "0.08, 2.00", "0.12, 2.40" ); }
        cell_fall (t)       { index_1 ("0.01, 0.08"); index_2 ("0.001, 0.20"); values ( "0.07, 1.80", "0.11, 2.20" ); }
        rise_transition (t) { index_1 ("0.01, 0.08"); index_2 ("0.001, 0.20"); values ( "0.03, 0.30", "0.04, 0.40" ); }
        fall_transition (t) { index_1 ("0.01, 0.08"); index_2 ("0.001, 0.20"); values ( "0.03, 0.30", "0.04, 0.40" ); }
      }
    }
  }
}
"#;

const NL: &str = "module top ( a, y ); input a; output y; wire n1;\n\
                  INV u1 ( .A(a), .Y(n1) ); INV u2 ( .A(n1), .Y(y) ); endmodule";

fn job() -> StaJob {
    StaJob {
        rc_model: "elmore".into(),
        input_delay_declared: true,
        design: "top".into(),
        netlist: "x".into(),
        libs: vec!["x".into()],
        spef: None,
        spef_more: Vec::new(),
        clock_port: "clk".into(),
        period_ns: 5.0,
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
        miller: 1.0, // disable SI so we isolate the Ceff effect
        xtalk_window: 0.0,
        scenarios: vec![],
        exceptions: vec![],
        async_groups: vec![],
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

#[test]
fn ceff_shields_far_cap_and_cuts_driver_delay() {
    let nl = netlist::parse(NL).unwrap();
    let lib = Lib::parse(LIB).unwrap();
    let with_r = analyze(&nl, &lib, &job(), Some(&Spef::parse(SPEF_R))).unwrap();
    let lumped = analyze(&nl, &lib, &job(), Some(&Spef::parse(SPEF_LUMPED))).unwrap();
    // Resistive shielding: the driver charges the near capacitance while the far 200 fF
    // sits behind 5 kΩ, so its cell delay is far smaller than driving all 202 fF lumped.
    //
    // ⚠️ THIS ASSERTION WAS ONCE WEAKENED ON A FALSE READING. It briefly said the driver
    // here was "too weak to shield (Rd ≈ 6.7k)" and asserted no shielding at all. That Rd
    // was an artefact: our table lookup CLAMPED past the end of the load axis, so two
    // lookups a hair apart returned the same number and `gateModelRd` came out zero-ish.
    // The reference extrapolates (`findValueIndex` returns `size-2` and `Table2::findValue`
    // uses the actual x), and with that fixed the fixture shields as it always should have.
    // 🔑 A fixture that stops showing an effect is evidence about the ENGINE first.
    assert!(
        with_r.wns > lumped.wns + 0.3,
        "Ceff should cut driver delay: with_r.wns={} lumped.wns={}",
        with_r.wns,
        lumped.wns
    );
}
