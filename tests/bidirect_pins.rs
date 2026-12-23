// Rules (reference graph, `makePinVertices` / `makePortInstanceEdges` / `makeWireEdgesFromPin`):
// a bidirectional pin or port has TWO vertices, a load and a driver. A delay arc INTO the pin ends
// at its driver vertex; an arc FROM it starts at its load vertex. A net's wire edges run from every
// driver to every load except the driver's own pin. The path from a pin's driver back into its own
// cell, and an inout port's load-to-driver path, are off by default (`sta_bidirect_inst_paths_enabled`).
// An inout port is both a start point (its input delay) and an end point (its output delay).
//
// Numbers from the reference timer on these same three cases (clock 5, input delay 0.2, output delay
// 0.3): a pad output at slack 3.00 (OE 0.2 + enable 1.5 = 1.7 against 4.7); a pad input at 4.05
// (0.2 + PAD->Y 0.7 = 0.9 against 5 - setup 0.05). Before this rule the pad was not timed at all.
use vyges_sta_si::engine::analyze_inputs;
use vyges_sta_si::job::StaJob;

const LIB: &str = r#"
library (bidir) {
  delay_model : table_lookup; nom_voltage : 1.0; nom_temperature : 25; nom_process : 1;
  time_unit : "1ns"; capacitive_load_unit (1, pf); voltage_unit : "1V"; current_unit : "1mA";
  input_threshold_pct_rise : 50; input_threshold_pct_fall : 50; output_threshold_pct_rise : 50; output_threshold_pct_fall : 50;
  slew_lower_threshold_pct_rise : 20; slew_upper_threshold_pct_rise : 80; slew_lower_threshold_pct_fall : 20; slew_upper_threshold_pct_fall : 80;
  cell (DFF) {
    ff (IQ, IQN) { clocked_on : "CK"; next_state : "D"; }
    pin (CK) { direction : input; clock : true; capacitance : 0.001; }
    pin (D) { direction : input; capacitance : 0.001;
      timing () { related_pin : "CK"; timing_type : setup_rising;
        rise_constraint (scalar) { values ("0.05"); } fall_constraint (scalar) { values ("0.05"); } } }
    pin (Q) { direction : output; function : "IQ";
      timing () { related_pin : "CK"; timing_type : rising_edge;
        cell_rise (scalar) { values ("0.1"); } cell_fall (scalar) { values ("0.1"); }
        rise_transition (scalar) { values ("0.05"); } fall_transition (scalar) { values ("0.05"); } } }
  }
  cell (PADIO) {
    pin (A) { direction : input; capacitance : 0.001; }
    pin (OE) { direction : input; capacitance : 0.001; }
    pin (PAD) { direction : inout; is_pad : true; capacitance : 0.002; function : "A"; three_state : "!OE";
      timing () { related_pin : "A"; timing_sense : positive_unate;
        cell_rise (scalar) { values ("1.0"); } cell_fall (scalar) { values ("1.0"); }
        rise_transition (scalar) { values ("0.05"); } fall_transition (scalar) { values ("0.05"); } }
      timing () { related_pin : "OE"; timing_type : three_state_enable; timing_sense : positive_unate;
        cell_rise (scalar) { values ("1.5"); } cell_fall (scalar) { values ("1.5"); }
        rise_transition (scalar) { values ("0.05"); } fall_transition (scalar) { values ("0.05"); } } }
    pin (Y) { direction : output; function : "PAD";
      timing () { related_pin : "PAD"; timing_sense : positive_unate;
        cell_rise (scalar) { values ("0.7"); } cell_fall (scalar) { values ("0.7"); }
        rise_transition (scalar) { values ("0.05"); } fall_transition (scalar) { values ("0.05"); } } }
  }
}
"#;

fn job(design: &str) -> StaJob {
    StaJob::parse(&format!("design: {design}\nnetlist: x\nlib: x\nclock: clk 5.0\ninput_delay: 0.2\noutput_delay: 0.3\ninput_slew: 0.05\noutput_load: 0\n"), ".").unwrap()
}

// A register and an enable drive a pad onto an inout port: the arcs into PAD reach the port.
#[test]
fn a_pad_output_is_timed_through_the_bidirectional_pin_to_its_inout_port() {
    let nl = "module o ( clk, oe, pad ); input clk, oe; inout pad; wire q;\n DFF r ( .CK(clk), .Q(q) );\n PADIO u ( .A(q), .OE(oe), .PAD(pad) );\nendmodule";
    let rep = analyze_inputs(nl, LIB, &job("o")).unwrap();
    assert_eq!(rep.worst_endpoint, "pad");
    assert!((rep.wns - 3.0).abs() < 1e-6, "pad = OE 0.2 + enable 1.5 against 5 - 0.3, got WNS {}", rep.wns);
}

// An inout port drives the pad's load vertex, PAD->Y, into a register. A and OE are unconnected:
// the pad's driver vertex is passive and the port is the net's only driver.
#[test]
fn a_pad_input_is_timed_from_the_inout_port_through_the_bidirectional_pin() {
    let nl = "module i ( clk, pad, q ); input clk; inout pad; output q; wire y;\n PADIO u ( .PAD(pad), .Y(y) );\n DFF r ( .CK(clk), .D(y), .Q(q) );\nendmodule";
    let rep = analyze_inputs(nl, LIB, &job("i")).unwrap();
    assert_eq!(rep.worst_endpoint, "r/D");
    assert!((rep.wns - 4.05).abs() < 1e-6, "r/D = 0.2 + PAD->Y 0.7 against 5 - setup 0.05, got WNS {}", rep.wns);
}

// Both ways on one pad. No wire edge runs from the pad's driver vertex to its own load vertex: with
// one, r2/D would be reached through the pad's own drive (OE 0.2 + 1.5 + 0.7 = 2.4, slack 2.55) and
// be the worst end. Its only arrival is the port's, so the pad output stays worst at 3.00.
#[test]
fn a_bidirectional_pin_does_not_drive_its_own_load_vertex() {
    let nl = "module b ( clk, oe, pad ); input clk, oe; inout pad; wire q, y;\n DFF r1 ( .CK(clk), .Q(q) );\n PADIO u ( .A(q), .OE(oe), .PAD(pad), .Y(y) );\n DFF r2 ( .CK(clk), .D(y) );\nendmodule";
    let rep = analyze_inputs(nl, LIB, &job("b")).unwrap();
    assert_eq!(rep.worst_endpoint, "pad");
    assert!((rep.wns - 3.0).abs() < 1e-6, "pad output 3.00; a self edge would make r2/D worst at 2.55, got WNS {}", rep.wns);
}

