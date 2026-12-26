//! STA job: the declarative description of what to analyze.
//!
//! A `.sta` job is a tiny `key: value` file (std-only parser — no deps):
//!
//! ```text
//! design:      top
//! netlist:     top.v               # gate-level structural Verilog
//! lib:         sky130_hd.lib        # one or more (comma-separated)
//! clock:       clk 5.0              # clock port + period (ns)
//! input_slew:  0.05                 # input transition, LIBRARY time units (default 0)
//! output_load: 0.005                # pF, load at primary outputs
//! late_derate: 1.05                 # OCV late derate on cell delays (default 1.0)
//! early_derate: 0.95                # OCV early derate (hold/min path; default 1.0)
//! # advanced OCV (optional) — choose ONE refinement over the flat derates above:
//! aocv_late:  1:1.10, 4:1.05, 8:1.02   # depth-dependent late derate (interpolated)
//! aocv_early: 1:0.90, 4:0.95, 8:0.98   # depth-dependent early derate
//! pocv_sigma: 0.05                  # POCV: per-stage 1-sigma as a fraction of delay
//! pocv_n:     3.0                   # POCV: number of sigmas (default 3.0)
//! ```
//!
//! **Multiple clocks** (and generated/divided clocks) are listed with one `clock:`
//! line each — `clock: <name> <source> <period>` (source is a port or `inst/pin`,
//! e.g. a divider output). Cross-domain paths get the tightest launch→capture edge
//! relation; same-domain paths use that domain's period.
//!
//! ```text
//! clock: clk    clk      10.0
//! clock: spiclk spi_clk   4.0
//! clock: divclk u_div/Q  20.0     # generated: divide-by-2 off an internal pin
//! ```
//!
//! An **MCMM** job instead lists per-corner scenario files (each a full `.sta`);
//! the engine runs all and reports the worst setup/hold across them:
//!
//! ```text
//! design:    top
//! scenarios: corner_ss.sta, corner_tt.sta, corner_ff.sta
//! ```

use std::collections::BTreeMap;
use std::path::Path;

/// One `set_driving_cell`: the library cell, the pin it drives from (`-from_pin`, else the
/// first of the cell's pins with an arc to `pin`) and to (`-pin`, else its one output), and the
/// transition at its input per edge `[rise, fall]` (`-input_transition_rise/-fall`, 0 when not
/// given), in the job's time unit.
#[derive(Debug, Clone, PartialEq)]
pub struct DriveSpec {
    pub cell: String,
    pub from_pin: Option<String>,
    pub pin: Option<String>,
    pub input_transition: [f64; 2],
}

/// One `set_input_transition` on input ports, as written: the object (a port, a pattern, or the
/// `*INPUTS*` of `[all_inputs]`, `-no_clocks` kept), and which edges (`-rise` / `-fall`, both
/// when neither) and analyses (`-min` / `-max`, both when neither) its value sets. Applied in
/// order — a later command replaces what it names — over `input_slew`.
#[derive(Debug, Clone, PartialEq)]
pub struct PortSlew {
    pub object: String,
    pub no_clocks: bool,
    pub rf: [bool; 2],
    pub mm: [bool; 2],
    pub value: f64,
}

/// One `set_input_delay` / `set_output_delay` as the timer applies it, in file order.
///
/// The reference keeps one delay object per port AND CLOCK EDGE (`InputDelay` / `OutputDelay`):
/// a command without `-add_delay` replaces every other edge's object on the port and sets the
/// slots it names; with `-add_delay` it merges into its own edge's object (the larger max, the
/// smaller min). See [`resolve_port_delays`].
#[derive(Debug, Clone, PartialEq, Default)]
pub struct IoDelaySpec {
    /// The ports (patterns) it names; with `all_but` set, the ports it LEAVES OUT.
    pub ports: Vec<String>,
    /// Every port but `ports` (`[all_inputs]` leaves out none).
    pub all_but: bool,
    pub clock: Option<String>,
    /// `-clock_fall`: relative to the clock's falling edge.
    pub clock_fall: bool,
    /// The edges (`-rise` / `-fall`) and analyses (`-min` / `-max`) it sets: `[rise, fall]`,
    /// `[min, max]`; both when neither is written.
    pub rf: [bool; 2],
    pub mm: [bool; 2],
    pub add: bool,
    /// The delay per `[min, max][rise, fall]`, with its clock's latency less the registers' put in
    /// (an input) or taken out (an output) — this timer leaves a latency that is the same on both
    /// sides of a path out of both (see `register_latency`).
    pub value: [[f64; 2]; 2],
}

/// One port's delay for one clock edge, resolved over every command that names the port: the
/// value per `[min, max][rise, fall]`, `None` where no command set it (that edge has no arrival,
/// or no requirement, in that analysis).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct PortDelay {
    pub clock: Option<String>,
    pub clock_fall: bool,
    pub value: [[Option<f64>; 2]; 2],
}

/// The delays on `port`, per clock edge, over `specs` in order (`Sdc::setInputDelay`: a command
/// without `-add_delay` deletes the port's delays on other clock edges and sets the slots it
/// names on its own; with it, the slots merge — the larger max and the smaller min).
pub fn resolve_port_delays(specs: &[IoDelaySpec], port: &str) -> Vec<PortDelay> {
    let mut out: Vec<PortDelay> = Vec::new();
    for d in specs {
        let named = d.ports.iter().any(|p| vyges_loom::sdc::object_matches(p, port));
        if named == d.all_but {
            continue;
        }
        let same = |e: &PortDelay| e.clock == d.clock && e.clock_fall == d.clock_fall;
        if !d.add {
            out.retain(same);
        }
        let k = match out.iter().position(same) {
            Some(k) => k,
            None => {
                out.push(PortDelay { clock: d.clock.clone(), clock_fall: d.clock_fall, value: [[None; 2]; 2] });
                out.len() - 1
            }
        };
        for (mm, row) in out[k].value.iter_mut().enumerate() {
            for (rf, slot) in row.iter_mut().enumerate() {
                if !(d.mm[mm] && d.rf[rf]) {
                    continue;
                }
                let v = d.value[mm][rf];
                *slot = Some(match (*slot, d.add) {
                    (Some(old), true) if mm == 1 => old.max(v),
                    (Some(old), true) => old.min(v),
                    _ => v,
                });
            }
        }
    }
    out
}

#[derive(Debug, Clone)]
pub struct StaJob {
    pub design: String,
    pub netlist: String,
    pub libs: Vec<String>,
    pub spef: Option<String>, // optional parasitics -> wire load + net delay
    /// Later SPEFs, in read order, each `(file, replace)`: the reference's second `read_spef` ADDS
    /// its parasitics to a net's network already read (`SpefReader::dspfBegin`: the network is
    /// found and nodes, caps and resistors are added to it), and `-replace` clears the network of
    /// each net the file names first. Nets a later file does not name keep their parasitics.
    pub spef_more: Vec<(String, bool)>,
    pub clock_port: String,   // primary clock (first); back-compat + report header
    pub period_ns: f64,
    // all clocks: (name, source port|inst/pin, period_ns). Empty -> single clock
    // synthesized from clock_port/period_ns. A generated/divided clock is just an
    // entry whose source is an internal pin and period the divided value.
    pub clocks: Vec<(String, String, f64)>,
    /// Transition at every input port, in the LIBRARY's time unit (ns for a ns library, ps for
    /// a ps one: it is applied as read, not scaled). Unset, it is 0, as the reference applies no
    /// input transition until a `set_input_transition` gives one.
    pub input_slew: f64,
    /// per-port `set_input_transition`s over `input_slew` — see [`PortSlew`]
    pub input_slews: Vec<PortSlew>,
    pub output_load: f64,
    // I/O timing budget (from SDC set_input_delay / set_output_delay). `input_delay`
    // is the default arrival at primary inputs; `output_delay` the external delay
    // that eats into the period at primary outputs. Per-port entries override.
    pub input_delay: f64,
    /// Whether an arrival was actually **declared** for ports the SDC does not name
    /// individually — by a job `input_delay:` key or an SDC default `set_input_delay`.
    ///
    /// A port with no declared arrival is **unconstrained**: it has no timing start point,
    /// so no path may begin there. Seeding it at 0 instead invents a launch at time zero,
    /// which is invisible on setup (a whole period of slack) and manufactures hold
    /// violations against a capture clock that has real insertion delay — measured at
    /// -1.07 ns against OpenSTA's +0.88 on a block whose SDC constrained no inputs.
    pub input_delay_declared: bool,
    pub output_delay: f64,
    /// `output_delay` applies to every output port (a `.sta` `output_delay:` key, or an SDC
    /// default). A port with neither it nor its own `set_output_delay` is UNCONSTRAINED: the
    /// reference makes no hold check there.
    pub output_delay_declared: bool,
    /// The reference's rule for an output with no output delay: UNCONSTRAINED, no setup check
    /// either. On for the Tcl adapter (a reference script); off for a `.sta` job, whose format
    /// has always checked every output at the default output delay.
    pub unconstrained_outputs: bool,
    /// Every `set_input_delay` (`set_output_delay`), in file order, with its clock, edge and
    /// flags — see [`IoDelaySpec`]; a delay on every input but some (`[lsearch -inline -all
    /// -not -exact [all_inputs] clk]`, `[remove_from_collection [all_inputs] clk]`) names the
    /// ports it leaves out.
    pub io_input_delays: Vec<IoDelaySpec>,
    pub io_output_delays: Vec<IoDelaySpec>,
    /// Delays on every input (output) but some as `(left out, value)`, for a job built by hand:
    /// consulted when no [`StaJob::io_input_delays`] entry covers the port, the last that covers
    /// it winning, relative to the primary clock. The SDC reader fills `io_input_delays` instead.
    pub io_input_all_but: Vec<(Vec<String>, f64)>,
    pub io_output_all_but: Vec<(Vec<String>, f64)>,
    /// `set_case_analysis` and `set_logic_*`, in file order: the constants [`crate::sim`]
    /// propagates and the arcs they cut.
    pub case_values: Vec<crate::sim::CaseSpec>,
    /// `set_disable_timing` and `unset_disable_timing`, in file order: the pins and arcs
    /// [`crate::disable`] takes out of the graph.
    pub disabled_timing: Vec<crate::sdc::ArcCmd>,
    /// `set_data_check` and `unset_data_check`, in file order, as the reader kept them: the
    /// checks [`crate::data_check`] makes between two data pins.
    pub data_check_cmds: Vec<crate::sdc::KeptCmd>,
    /// `set_max_time_borrow`, in file order, as the reader kept them: the borrow limits of latch
    /// data pins, enable pins, latch instances and clocks (`Sdc::latchBorrowLimit`).
    pub max_time_borrow: Vec<crate::sdc::KeptCmd>,
    // clock uncertainty (SDC set_clock_uncertainty): tightens setup required time,
    // relaxes hold required time.
    pub setup_uncertainty: f64,
    pub hold_uncertainty: f64,
    /// Each clock's own uncertainty, `(clock, setup, hold)`: a check takes its TARGET clock's
    /// (`PathEnd::checkTgtClkUncertainty`: the capture clock path's, else the target clock
    /// edge's clock's — an output delay's own clock), 0 for a clock with none. Empty: every
    /// check takes [`StaJob::setup_uncertainty`] / [`StaJob::hold_uncertainty`] (a job built by
    /// hand, or an uncertainty on pins, which this timer does not tell apart per clock).
    pub clock_uncertainty: Vec<(String, f64, f64)>,
    pub late_derate: f64,
    pub early_derate: f64, // OCV early derate on cell delays for the hold (min) path
    // OCV mode (resolved at analysis time): POCV if pocv_sigma > 0, else AOCV if an
    // aocv table is present, else flat (the late/early scalar derates above).
    pub pocv_sigma: f64, // POCV 1-sigma as a fraction of each stage's nominal delay
    pub pocv_n: f64,     // number of sigmas for the statistical bound (default 3.0)
    pub aocv_late: Vec<(f64, f64)>, // AOCV late derate vs path depth: (stages, derate)
    pub aocv_early: Vec<(f64, f64)>, // AOCV early derate vs path depth
    pub miller: f64,     // crosstalk Miller coupling factor (2.0 worst late; 1.0 disables SI)
    /// Interconnect delay model. `"elmore"` (default) is the transcription of OpenSTA's own
    /// default calculator, `dmp_ceff_elmore` — per-sink Elmore converted to a delay and a
    /// degraded slew at the library thresholds. `"transient"` selects our waveform-into-RC
    /// model instead; it is an ADDITION and has to be asked for, because for two years it
    /// silently took precedence over the reference model and nothing said so.
    pub rc_model: String,
    pub xtalk_window: f64, // ns — guard band added to the slew-derived switching window
    pub crpr: bool, // remove clock-reconvergence pessimism on the shared clock path (default true)
    pub pba: bool, // path-based analysis: re-time critical paths with path-local slews (default false)
    // MCMM: when non-empty, this is a multi-corner/multi-mode job — each entry is a
    // path to a single-scenario `.sta`; the engine runs all and reports the worst
    // setup and worst hold across them. The fields above are then unused.
    pub scenarios: Vec<String>,
    pub exceptions: Vec<Exception>, // false-path / multicycle timing exceptions
    /// The SDC's `set_max_delay` / `set_min_delay`; one this timer cannot match covers nothing
    /// (`crate::exc::unmatchable_delay`) and is reported.
    pub path_delays: Vec<crate::sdc::PathDelayCmd>,
    /// `set_clock_groups -asynchronous` groups (clock names). Launch<->capture
    /// paths crossing two different groups are cut (setup and hold).
    pub async_groups: Vec<Vec<String>>,
    /// The SDC's `set_clock_groups`, per command — when present, the clock separation rule
    /// (`crate::sdc::clocks_unrelated`) is read from these, not from `async_groups`.
    pub clock_groups: Vec<crate::sdc::ClockGroups>,
    /// Clocks timed IDEAL, by source (port or `inst/pin`) -> the clock transition `[rise, fall]`
    /// at their register clock pins. An SDC clock is ideal unless `set_propagated_clock` names
    /// it, as in the reference; a `.sta` file's own `clock:` lines are propagated (that format's
    /// rule), so they never appear here.
    pub ideal_clocks: std::collections::BTreeMap<String, [f64; 2]>,
    /// Each clock's rise and fall edge times by name (`create_clock -waveform`, and the waveform
    /// `create_generated_clock` derives from its master); a clock with none rises at 0 and falls
    /// half a period on.
    pub clock_waveforms: std::collections::BTreeMap<String, [f64; 2]>,
    /// `set_driving_cell` per input port, in the SDC's order (a later one for the same port
    /// wins): the port (`*INPUTS*` for every input, the clock source included, as `all_inputs`
    /// names them) and the cell that drives it. A `.sta` file's `driving_cell: CELL/PIN` is one
    /// for every input.
    pub driving_cells: Vec<(String, DriveSpec)>,
    pub sdc: Option<String>, // optional SDC constraints file (merged at load)
    /// Optional `vyges-metadata.json`. Only the constraint linter reads it, for the IP's
    /// declared `clock_domains` — the one input that says how many clocks the design was
    /// *supposed* to have, which neither the netlist nor the SDC can supply.
    pub metadata: Option<String>,
    pub base_dir: String,
}

impl StaJob {
    /// The input delays on `port`, per clock edge: its own commands, else a hand-built
    /// every-port-but delay, else the declared default (relative to the primary clock). Empty:
    /// the port is **unconstrained** and starts no timed path.
    pub fn input_delays_for(&self, port: &str) -> Vec<PortDelay> {
        let own = resolve_port_delays(&self.io_input_delays, port);
        if !own.is_empty() {
            return own;
        }
        all_but(&self.io_input_all_but, port)
            .or(if self.input_delay_declared { Some(self.input_delay) } else { None })
            .map(|v| vec![PortDelay { clock: None, clock_fall: false, value: [[Some(v); 2]; 2] }])
            .unwrap_or_default()
    }

    /// The latest input arrival declared for `port` (any clock edge, either data edge), `None`
    /// when the port is unconstrained.
    pub fn input_delay_for(&self, port: &str) -> Option<f64> {
        latest(&self.input_delays_for(port))
    }

    /// The input transition of input port `port`, `[analysis][edge]` (analysis 0 early / min,
    /// 1 late / max; edge 0 rise): `input_slew`, then every `set_input_transition` naming the port
    /// in order, each setting the edges and analyses it names. `is_clock`: the port is a clock
    /// source, which `[all_inputs -no_clocks]` leaves out.
    pub fn input_slew_for(&self, port: &str, is_clock: bool) -> [[f64; 2]; 2] {
        let mut s = [[self.input_slew; 2]; 2];
        for p in &self.input_slews {
            let hit = if p.object == "*INPUTS*" { !(p.no_clocks && is_clock) } else { vyges_loom::sdc::object_matches(&p.object, port) };
            if !hit {
                continue;
            }
            for (mm, row) in s.iter_mut().enumerate() {
                for (rf, v) in row.iter_mut().enumerate() {
                    if p.mm[mm] && p.rf[rf] {
                        *v = p.value;
                    }
                }
            }
        }
        s
    }

    /// Whether output port `port` carries an output delay — its own, or a declared default. One
    /// that does not is unconstrained (no hold check there, as in the reference).
    pub fn output_delay_declared_for(&self, port: &str) -> bool {
        self.output_delay_declared
            || !resolve_port_delays(&self.io_output_delays, port).is_empty()
            || all_but(&self.io_output_all_but, port).is_some()
    }

    /// The output delays on `port`, per clock edge: its own commands, else a hand-built
    /// every-port-but delay, else the default `output_delay` (relative to the primary clock).
    pub fn output_delays_for(&self, port: &str) -> Vec<PortDelay> {
        let own = resolve_port_delays(&self.io_output_delays, port);
        if !own.is_empty() {
            return own;
        }
        let v = all_but(&self.io_output_all_but, port).unwrap_or(self.output_delay);
        vec![PortDelay { clock: None, clock_fall: false, value: [[Some(v); 2]; 2] }]
    }

    /// The largest (setup) output delay on `port`, any clock edge, either data edge.
    pub fn output_delay_for(&self, port: &str) -> f64 {
        latest(&self.output_delays_for(port)).unwrap_or(self.output_delay)
    }
}

/// The largest max value over `delays`, either data edge.
fn latest(delays: &[PortDelay]) -> Option<f64> {
    delays.iter().flat_map(|d| d.value[1].iter().flatten()).copied().reduce(f64::max)
}

/// Timing exception types now live in the shared `vyges-loom` SDC model; re-export
/// them so `crate::job::{Exception, ExcKind}` keeps resolving across the engine.
/// FalsePath drops the path from both setup and hold; Multicycle(n) moves the
/// setup capture n cycles out (hold by n−1).
pub use crate::sdc::{ExcKind, Exception};

#[derive(Debug)]
pub struct JobError(pub String);
impl std::fmt::Display for JobError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "job error: {}", self.0)
    }
}
impl std::error::Error for JobError {}

fn strip_comment(line: &str) -> &str {
    match line.find('#') {
        Some(i) => &line[..i],
        None => line,
    }
}

/// Each clock's final `set_clock_uncertainty` per side, `(clock, setup, hold)`: each command sets
/// the sides it names (both without `-setup` / `-hold`) on each clock, the last one winning
/// (`ClockUncertainties::setValue`). Between clocks (`-from` / `-to`) is not applied here. Empty
/// when no clock has one, or when one is on pins: those are kept design-wide (see
/// [`StaJob::clock_uncertainty`]).
pub(crate) fn clock_uncertainty(sdc: &crate::sdc::Sdc) -> Vec<(String, f64, f64)> {
    let on_clocks: Vec<&crate::sdc::ClockUncertainty> = sdc.uncertainties.iter().filter(|u| u.from.is_empty() && u.to.is_empty()).collect();
    let is_clock = |o: &str| sdc.clocks.iter().any(|c| c.name == o);
    if on_clocks.iter().any(|u| u.objects.iter().any(|o| !is_clock(o))) {
        return Vec::new();
    }
    let mut out: Vec<(String, f64, f64)> = Vec::new();
    for u in on_clocks {
        for o in &u.objects {
            let i = match out.iter().position(|e| &e.0 == o) {
                Some(i) => i,
                None => {
                    out.push((o.clone(), 0.0, 0.0));
                    out.len() - 1
                }
            };
            if u.setup {
                out[i].1 = u.value;
            }
            if u.hold {
                out[i].2 = u.value;
            }
        }
    }
    out
}

/// Parse `depth:derate` pairs, e.g. `1:1.10, 2:1.07, 4:1.04` -> [(1,1.10),...].
fn pairs(s: &str) -> Vec<(f64, f64)> {
    let mut v: Vec<(f64, f64)> = s
        .split(',')
        .filter_map(|p| {
            let (a, b) = p.split_once(':')?;
            Some((a.trim().parse().ok()?, b.trim().parse().ok()?))
        })
        .collect();
    v.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
    v
}

impl StaJob {
    pub fn parse(text: &str, base_dir: &str) -> Result<StaJob, JobError> {
        let mut kv: BTreeMap<String, String> = BTreeMap::new();
        // clock lines are collected separately — a BTreeMap would dedupe multiple.
        let mut clocks: Vec<(String, String, f64)> = Vec::new();
        let mut exceptions: Vec<Exception> = Vec::new();
        for raw in text.lines() {
            let line = strip_comment(raw).trim();
            if line.is_empty() {
                continue;
            }
            let (k, v) = line
                .split_once(':')
                .ok_or_else(|| JobError(format!("expected 'key: value', got {line:?}")))?;
            let key = k.trim().to_lowercase();
            if key == "clock" {
                // `clock: <port> <period>`  or  `clock: <name> <source> <period>`
                let toks: Vec<&str> = v.split_whitespace().collect();
                let (name, src, per) = match toks.as_slice() {
                    [src, per] => (src.to_string(), src.to_string(), per),
                    [name, src, per] => (name.to_string(), src.to_string(), per),
                    _ => {
                        return Err(JobError(
                            "clock needs 'port period' or 'name source period'".into(),
                        ))
                    }
                };
                let period: f64 = per
                    .parse()
                    .map_err(|_| JobError(format!("bad clock period: {per:?}")))?;
                clocks.push((name, src, period));
                continue;
            }
            if key == "false_path" || key == "multicycle" {
                // `false_path: <from> <to>`   `multicycle: <from> <to> <cycles>`
                let t: Vec<&str> = v.split_whitespace().collect();
                let exc = match (key.as_str(), t.as_slice()) {
                    // The job-file form names one object per side; the SDC form can name many
                    // (`-from [list ...]`), which is why the model holds sets.
                    ("false_path", [from, to]) => Exception {
                        kind: ExcKind::FalsePath,
                        from: vec![from.to_string()],
                        to: vec![to.to_string()],
                        ..Default::default()
                    },
                    ("multicycle", [from, to, n]) => {
                        let cyc: u32 = n
                            .parse()
                            .map_err(|_| JobError(format!("bad multicycle count: {n:?}")))?;
                        Exception {
                            kind: ExcKind::Multicycle(cyc),
                            from: vec![from.to_string()],
                            to: vec![to.to_string()],
                            ..Default::default()
                        }
                    }
                    _ => return Err(JobError(format!("bad exception: {line:?}"))),
                };
                exceptions.push(exc);
                continue;
            }
            // `lib:` may be repeated, one library a line; dropping all but the last one leaves
            // cells without timing and no word about it.
            if key == "lib" {
                if let Some(libs) = kv.get_mut("lib") {
                    libs.push(',');
                    libs.push_str(v.trim());
                    continue;
                }
            }
            kv.insert(key, v.trim().to_string());
        }
        let get = |k: &str| {
            kv.get(k)
                .cloned()
                .ok_or_else(|| JobError(format!("missing key: {k}")))
        };
        let split_list = |s: &str| {
            s.split(',')
                .map(|t| t.trim().to_string())
                .filter(|t| !t.is_empty())
                .collect::<Vec<_>>()
        };
        let scenarios = kv
            .get("scenarios")
            .map(|s| split_list(s))
            .unwrap_or_default();
        let mcmm = !scenarios.is_empty();
        let sdc = kv.get("sdc").filter(|s| !s.is_empty()).cloned();
        let metadata = kv.get("metadata").filter(|s| !s.is_empty()).cloned();
        // clock/netlist/lib are required for a single run, optional for an MCMM job
        // or when an SDC supplies the clock (merged in `load`).
        let (clock_port, period_ns) = match clocks.first() {
            Some((_, src, per)) => (src.clone(), *per),
            None if mcmm || sdc.is_some() => (String::new(), 0.0),
            None => return Err(JobError("missing key: clock".into())),
        };
        let num = |k: &str, d: f64| kv.get(k).and_then(|s| s.parse().ok()).unwrap_or(d);
        let job = StaJob {
            design: get("design")?,
            netlist: kv.get("netlist").cloned().unwrap_or_default(),
            libs: kv.get("lib").map(|s| split_list(s)).unwrap_or_default(),
            spef: kv.get("spef").filter(|s| !s.is_empty()).cloned(),
            spef_more: Vec::new(),
            clock_port,
            period_ns,
            clocks,
            // Unset: 0, as the reference (an input port has no transition until
            // `set_input_transition` sets one). Was 0.05, which moved every register clock
            // arrival on a job that left it out.
            input_slew: num("input_slew", 0.0),
            input_slews: Vec::new(),
            output_load: num("output_load", 0.005),
            input_delay: num("input_delay", 0.0),
            input_delay_declared: kv.contains_key("input_delay"),
            output_delay_declared: kv.contains_key("output_delay"),
            unconstrained_outputs: false,
            output_delay: num("output_delay", 0.0),
            io_input_delays: Vec::new(),
            io_output_delays: Vec::new(),
            io_input_all_but: Vec::new(),
            io_output_all_but: Vec::new(),
            case_values: Vec::new(),
            disabled_timing: Vec::new(),
            data_check_cmds: Vec::new(),
            max_time_borrow: Vec::new(),
            setup_uncertainty: num("setup_uncertainty", 0.0),
            hold_uncertainty: num("hold_uncertainty", 0.0),
            clock_uncertainty: Vec::new(),
            late_derate: num("late_derate", 1.0),
            early_derate: num("early_derate", 1.0),
            pocv_sigma: num("pocv_sigma", 0.0),
            pocv_n: num("pocv_n", 3.0),
            aocv_late: kv.get("aocv_late").map(|s| pairs(s)).unwrap_or_default(),
            aocv_early: kv.get("aocv_early").map(|s| pairs(s)).unwrap_or_default(),
            miller: num("miller", 2.0),
            rc_model: kv
                .get("rc_model")
                .filter(|s| !s.is_empty())
                .cloned()
                .unwrap_or_else(|| "elmore".into()),
            xtalk_window: num("xtalk_window", 0.0), // guard band on top of slew-derived window
            crpr: kv
                .get("crpr")
                .map(|s| s != "false" && s != "0")
                .unwrap_or(true),
            pba: kv
                .get("pba")
                .map(|s| s == "true" || s == "1")
                .unwrap_or(false),
            scenarios,
            exceptions,
            path_delays: Vec::new(),
            async_groups: Vec::new(),
            clock_groups: Vec::new(),
            ideal_clocks: Default::default(),
            clock_waveforms: Default::default(),
            driving_cells: kv
                .get("driving_cell")
                .filter(|s| !s.is_empty())
                .map(|s| {
                    let (cell, pin) = s.split_once('/').map_or((s.as_str(), None), |(c, p)| (c, Some(p.to_string())));
                    vec![("*INPUTS*".to_string(), DriveSpec { cell: cell.to_string(), from_pin: None, pin, input_transition: [0.0; 2] })]
                })
                .unwrap_or_default(),
            sdc,
            metadata,
            base_dir: base_dir.to_string(),
        };
        // When an SDC supplies the clock, defer the final validation until after
        // it is merged in `load`; a bare clockless job (no SDC) still fails here.
        if job.sdc.is_none() {
            job.validate()?;
        }
        Ok(job)
    }

    pub fn load(path: &str) -> Result<StaJob, JobError> {
        let text = std::fs::read_to_string(path).map_err(|e| JobError(format!("{path}: {e}")))?;
        let base = Path::new(path)
            .parent()
            .and_then(|p| p.to_str())
            .unwrap_or(".");
        let mut job = StaJob::parse(&text, base)?;
        if let Some(sdc_path) = job.sdc.clone() {
            let sdc = job.load_sdc(&sdc_path).map_err(JobError)?;
            merge_sdc_into(&sdc, &mut job);
            job.validate()?; // now that SDC has supplied the clock
        }
        Ok(job)
    }

    /// The job's constraints, read as the reference reads them after linking: a file whose
    /// object queries (`-filter`, `-of_objects`) need the design is read again against the
    /// job's netlist and libraries, and each generated clock then takes its waveform from the
    /// master the design gives it (`Sta::updateGeneratedClks`, after the read: a `-source` with
    /// no clock defined on it is traced back through the netlist to one). Read plainly otherwise,
    /// so a file with neither costs nothing.
    pub fn load_sdc(&self, sdc_path: &str) -> Result<crate::sdc::Sdc, String> {
        let resolved = self.resolve(sdc_path);
        let plain = crate::sdc::Sdc::load(&resolved).map_err(|e| e.to_string())?;
        let has_generated = plain.clocks.iter().any(|c| c.generated.is_some());
        if (plain.unevaluated_queries.is_empty() && !has_generated) || self.netlist.is_empty() {
            return Ok(plain);
        }
        let nl = crate::engine::load_netlist(&self.resolve(&self.netlist)).map_err(|e| e.to_string())?;
        let lib = if self.libs.is_empty() { crate::liberty::Lib::default() } else { crate::engine::load_libs(self, crate::liberty::LibOpts::default()).map_err(|e| e.to_string())? };
        let mut sdc = if plain.unevaluated_queries.is_empty() {
            plain
        } else {
            let design = crate::sdc::SdcDesign::from_netlist(&nl, Some(&lib));
            crate::sdc::Sdc::load_with(&resolved, &design).map_err(|e| e.to_string())?
        };
        vyges_loom::sdc_genclk::update_generated_clks(&mut sdc, &nl, &lib);
        Ok(sdc)
    }

    pub fn resolve(&self, rel: &str) -> String {
        if Path::new(rel).is_absolute() || self.base_dir.is_empty() {
            rel.to_string()
        } else {
            Path::new(&self.base_dir)
                .join(rel)
                .to_string_lossy()
                .into_owned()
        }
    }

    /// True when this job orchestrates multiple corner/mode scenarios.
    pub fn is_mcmm(&self) -> bool {
        !self.scenarios.is_empty()
    }

    fn validate(&self) -> Result<(), JobError> {
        if self.is_mcmm() {
            return Ok(()); // each scenario file is validated when it's loaded
        }
        if self.netlist.is_empty() || self.libs.is_empty() {
            return Err(JobError("netlist and at least one lib are required".into()));
        }
        if self.clock_port.is_empty() || self.period_ns <= 0.0 {
            return Err(JobError("clock port + positive period required".into()));
        }
        Ok(())
    }
}

/// Merge loom's parsed SDC constraints onto a [`StaJob`] — the STA-specific
/// half of SDC handling (loom owns the *parser*; this owns the *mapping to the
/// timing job*). Relocated here when the SDC reader moved to `vyges-loom`.
///
/// The job keeps its design / netlist / lib / spef; SDC supplies the timing
/// intent. Explicit `.sta` values are kept where SDC is silent.
pub fn merge_sdc_into(sdc: &crate::sdc::Sdc, job: &mut StaJob) {
    // asynchronous clock groups: cut cross-group paths (setup + hold).
    if !sdc.async_groups.is_empty() {
        job.async_groups = sdc.async_groups.clone();
    }
    job.clock_groups = sdc.clock_groups.clone();
    job.ideal_clocks = ideal_clocks(sdc);
    // clocks: SDC is authoritative when present.
    if !sdc.clocks.is_empty() {
        // `create_clock -period P {a b c}` is ONE clock on three ports, each a clock source:
        // one entry per source, all under the clock's name (a virtual clock keeps its one
        // sourceless entry). Keeping only the first left the others' registers unclocked.
        job.clocks = sdc
            .clocks
            .iter()
            .flat_map(|c| {
                let srcs = if c.sources.is_empty() { vec![c.source.clone()] } else { c.sources.clone() };
                srcs.into_iter().map(move |s| (c.name.clone(), s, c.period))
            })
            .collect();
        // A VIRTUAL CLOCK HAS NO SOURCE, and that is a legal SDC construct rather than an
        // omission: `create_clock -name clk -period 1.0` with no object list defines a reference
        // clock for I/O budgeting that launches nothing inside this design. It carries the
        // period and the I/O delays, which is exactly what a block constrained only at its
        // boundary needs, so it must not be rejected for want of a port.
        //
        // Its NAME stands in as the clock's identifier. That is also what the reader used to
        // hand over — it defaulted a sourceless clock's source to its own name — which made a
        // virtual clock indistinguishable from a real one on a port of that name, and would
        // silently launch through such a port if the design happened to have one.
        job.clock_waveforms = sdc.clocks.iter().filter_map(|c| c.waveform.as_ref().filter(|w| w.len() >= 2).map(|w| (c.name.clone(), [w[0], w[1]]))).collect();
        let c = &job.clocks[0];
        job.clock_port = if c.1.is_empty() { c.0.clone() } else { c.1.clone() };
        job.period_ns = c.2;
    }
    // I/O timing: default + per-port.
    //
    // ⛔ Clock latency is NOT added to the I/O delays. It was — the largest `set_clock_latency`
    // value onto every input and output delay — and the reference does no such thing: a clock's
    // latency (source or network, ideal or propagated clock) is on BOTH the launch and the capture
    // side of a path, so on a path launched and captured by one clock it cancels. Measured on a
    // two-flop design with an input and an output delay: every slack in the reference is the same
    // with 0, 0.5 network, 0.4 source and both; folding it in moved the worst slack by exactly
    // the latency. What is added is the DIFFERENCE between the I/O delay clock's latency and the
    // registers' (`register_latency`): zero on one ideal clock, the whole latency of a virtual
    // clock against a propagated register clock. Where latency does not cancel otherwise
    // (register clocks with different latencies, latency on a pin) see `latency_not_modelled`.
    // ⛔ An every-input-but delay names the ports it LEAVES OUT: read as named ports, the delay
    // went onto the one port it excluded and off every other.
    // Each command keeps its clock, edge (`-clock_fall`), analyses and data edges, `-add_delay`
    // and the latency it says it includes (`IoDelaySpec`); before, every delay was one number
    // relative to the primary clock.
    let ideal = ideal_clocks(sdc);
    // The latency the registers' clocks leave out of every arrival here, when it is one value
    // (see `register_latency`): an I/O delay's clock latency is put in relative to it.
    let baseline = register_latency(sdc);
    let spec = |d: &vyges_loom::sdc::IoDelay, input: bool| -> IoDelaySpec {
        let has = |f: &str| d.flags.iter().any(|x| x == f);
        let pick = |a: &str, b: &str| if has(a) || has(b) { [has(a), has(b)] } else { [true, true] };
        let mut value = [[d.value; 2]; 2];
        if let (Some(c), Some(b)) = (&d.clock, baseline) {
            // The reference's clock edge for an I/O delay (`Search::inputDelayClkArrival`; an output
            // delay's target clock, `PathEnd::checkTgtClkDelay` on an ideal clock): the edge plus
            // the clock's source latency unless `-source_latency_included`, plus its network
            // latency when the clock is ideal (a virtual clock is) unless
            // `-network_latency_included`; at the clock's own edge, an input's at the analysis's
            // latency, an output's at the target clock's (the other analysis). Put in less the
            // registers' own (`b`), which this timer leaves out of both sides of a path: a
            // virtual clock's latency moves every I/O path against a propagated register clock,
            // and cancels against an ideal one of the same latency.
            let ce = usize::from(has("-clock_fall"));
            let lat = |mm: usize| -> f64 {
                let mut v = 0.0;
                if !has("-source_latency_included") {
                    v += clock_latency(sdc, c, true, mm, ce);
                }
                if !has("-network_latency_included") && clock_is_ideal(sdc, &ideal, c) {
                    v += clock_latency(sdc, c, false, mm, ce);
                }
                v
            };
            for (mm, row) in value.iter_mut().enumerate() {
                for v in row.iter_mut() {
                    *v += if input { lat(mm) - b } else { b - lat(1 - mm) };
                }
            }
        } else if let Some(c) = &d.clock {
            let is_ideal = clock_is_ideal(sdc, &ideal, c);
            for (mm, row) in value.iter_mut().enumerate() {
                for (rf, v) in row.iter_mut().enumerate() {
                    // `inputDelayClkArrival`: source latency unless `-source_latency_included`,
                    // network latency on an ideal clock unless `-network_latency_included`.
                    let mut included = 0.0;
                    if has("-source_latency_included") {
                        included += clock_latency(sdc, c, true, mm, rf);
                    }
                    if has("-network_latency_included") && is_ideal {
                        included += clock_latency(sdc, c, false, mm, rf);
                    }
                    *v += if input { -included } else { included };
                }
            }
        }
        let all_but = d.default || d.accessor.ends_with("_except");
        IoDelaySpec {
            ports: if d.default { Vec::new() } else { d.ports.clone() },
            all_but,
            clock: d.clock.clone(),
            clock_fall: has("-clock_fall"),
            rf: pick("-rise", "-fall"),
            mm: pick("-min", "-max"),
            add: has("-add_delay"),
            value,
        }
    };
    for d in &sdc.input_delays {
        if d.default {
            job.input_delay = d.value;
            job.input_delay_declared = true;
        }
        job.io_input_delays.push(spec(d, true));
    }
    for d in &sdc.output_delays {
        if d.default {
            job.output_delay = d.value;
            job.output_delay_declared = true;
        }
        job.io_output_delays.push(spec(d, false));
    }
    job.setup_uncertainty = sdc.setup_uncertainty;
    job.hold_uncertainty = sdc.hold_uncertainty;
    job.clock_uncertainty = clock_uncertainty(sdc);
    // Each command on the ports it names, per edge and analysis (the reference's
    // `Sdc::setInputSlew`); one design-wide value let the last command set every input's slew.
    for e in sdc.env.iter().filter(|e| e.cmd == "set_input_transition") {
        let has = |f: &str| e.flags.iter().any(|x| x == f);
        let rf = if has("-rise") || has("-fall") { [has("-rise"), has("-fall")] } else { [true, true] };
        let mm = if has("-min") || has("-max") { [has("-min"), has("-max")] } else { [true, true] };
        let no_clocks = e.accessor_flags.iter().any(|f| f == "-no_clocks");
        // every input, both edges, both analyses: also the design-wide `input_slew` that
        // consumers reading the scalar see
        if e.objects.iter().any(|o| o == "*INPUTS*") && !no_clocks && rf == [true, true] && mm == [true, true] {
            job.input_slew = e.value;
        }
        for o in &e.objects {
            job.input_slews.push(PortSlew { object: o.clone(), no_clocks, rf, mm, value: e.value });
        }
    }
    for d in &sdc.driving_cells {
        let Some(cell) = d.lib_cell.clone() else { continue };
        let spec = DriveSpec { cell, from_pin: d.from_pin.clone(), pin: d.pin.clone(), input_transition: d.input_transition };
        for o in &d.objects {
            job.driving_cells.push((o.clone(), spec.clone()));
        }
    }
    if let Some(v) = sdc.load {
        job.output_load = v;
    }
    if let Some(v) = sdc.late_derate {
        job.late_derate = v;
    }
    if let Some(v) = sdc.early_derate {
        job.early_derate = v;
    }
    // An exception naming an object kind this timer cannot match is refused here, as the
    // reader refuses what it cannot express: never applied, and counted on the health line.
    let clocks: Vec<&str> = sdc.clocks.iter().map(|c| c.name.as_str()).collect();
    job.exceptions.extend(sdc.exceptions.iter().cloned().map(|mut e| {
        if e.refused.is_none() {
            e.refused = crate::exc::unmatchable(&e, &clocks);
        }
        e
    }));
    job.path_delays.extend(sdc.path_delays.iter().cloned());
    // Constants: `set_logic_*` and `set_case_analysis` in file order (the reference seeds the
    // logic values before the case values, and a case value wins on a pin that has both).
    let narrowed = |o: &crate::sdc::Objects| !o.keys.is_empty() || o.flags.iter().any(|f| !f.starts_with("-hier"));
    job.case_values.extend(sdc.logic_values.iter().chain(&sdc.case_values).map(|c| crate::sim::CaseSpec {
        cmd: c.cmd.clone(),
        value: c.value.clone(),
        accessor: c.written.accessor.clone(),
        narrowed: narrowed(&c.written),
        names: c.objects.clone(),
    }));
    job.disabled_timing.extend(sdc.disabled_timing.iter().cloned());
    job.data_check_cmds.extend(sdc.kept.iter().filter(|c| c.cmd.ends_with("_data_check")).cloned());
    job.max_time_borrow.extend(sdc.kept.iter().filter(|c| c.cmd == "set_max_time_borrow").cloned());
}

/// The clock latency a constraint file states that this timer does not model, in words — `None`
/// when every latency cancels (one latency per clock, the same for every clock, on clocks only).
/// A latency on a clock is on both sides of a path that clock launches and captures; it moves a
/// slack only between clocks of different latency, when it is on a pin or port rather than a
/// clock, or when an I/O delay declares it already includes the latency.
/// The last every-port-but delay in `list` that covers `port`: one whose left-out ports do not
/// match it.
fn all_but(list: &[(Vec<String>, f64)], port: &str) -> Option<f64> {
    list.iter().rev().find(|(out, _)| !out.iter().any(|p| vyges_loom::sdc::object_matches(p, port))).map(|(_, v)| *v)
}

/// The clock latency `set_clock_latency` gives clock `clock` (`source`: `-source`, else network)
/// for analysis `mm` (0 min / early, 1 max / late) and edge `rf` (0 rise): the last command that
/// names the clock and that slot.
fn clock_latency(sdc: &crate::sdc::Sdc, clock: &str, source: bool, mm: usize, rf: usize) -> f64 {
    let mut v = 0.0;
    for l in sdc.clock_latencies.iter().filter(|l| l.accessor == "get_clocks" && l.objects.iter().any(|o| o == clock)) {
        let has = |f: &str| l.flags.iter().any(|x| x == f);
        if has("-source") != source {
            continue;
        }
        let min = has("-min") || has("-early");
        let max = has("-max") || has("-late");
        let mm_ok = (!min && !max) || (mm == 0 && min) || (mm == 1 && max);
        let rf_ok = (!has("-rise") && !has("-fall")) || (rf == 0 && has("-rise")) || (rf == 1 && has("-fall"));
        if mm_ok && rf_ok {
            v = l.value;
        }
    }
    v
}

/// Is clock `c` ideal: not propagated, or virtual.
fn clock_is_ideal(sdc: &crate::sdc::Sdc, ideal: &std::collections::BTreeMap<String, [f64; 2]>, c: &str) -> bool {
    sdc.clocks.iter().find(|k| k.name == c).is_some_and(|k| k.sources.iter().any(|s| ideal.contains_key(s)) || k.is_virtual())
}

/// The clock latency the reference puts on a register's clock edge and this timer leaves out,
/// when every register clock (every clock with a source) has the same one on every edge and in
/// both analyses: its source latency, plus its network latency on an ideal clock (a propagated
/// clock's network delay is timed through the network). `Some(0.0)` with no register clock;
/// `None` when they differ (then nothing cancels and `latency_not_modelled` says so).
pub fn register_latency(sdc: &crate::sdc::Sdc) -> Option<f64> {
    let ideal = ideal_clocks(sdc);
    let mut vals = Vec::new();
    for c in sdc.clocks.iter().filter(|c| !c.is_virtual()) {
        for mm in 0..2 {
            for rf in 0..2 {
                let net = if clock_is_ideal(sdc, &ideal, &c.name) { clock_latency(sdc, &c.name, false, mm, rf) } else { 0.0 };
                vals.push(clock_latency(sdc, &c.name, true, mm, rf) + net);
            }
        }
    }
    let first = vals.first().copied().unwrap_or(0.0);
    vals.iter().all(|v| *v == first).then_some(first)
}

pub fn latency_not_modelled(sdc: &crate::sdc::Sdc) -> Option<String> {
    if sdc.clock_latencies.is_empty() {
        return None;
    }
    let mut why = Vec::new();
    if sdc.clock_latencies.iter().any(|l| l.accessor != "get_clocks") {
        why.push("set on a pin or port".to_string());
    }
    // per clock and kind (source / network), the values stated
    let mut per: std::collections::BTreeMap<(bool, String), Vec<f64>> = Default::default();
    for l in sdc.clock_latencies.iter().filter(|l| l.accessor == "get_clocks") {
        let source = l.flags.iter().any(|f| f == "-source");
        for c in &l.objects {
            per.entry((source, c.clone())).or_default().push(l.value);
        }
    }
    // a virtual clock's latency is put on the I/O delays (relative to the registers'), and a
    // propagated clock's network latency is its network: only the register clocks' must agree
    let ideal = ideal_clocks(sdc);
    let clocks: std::collections::BTreeSet<&String> = sdc.clocks.iter().filter(|c| !c.is_virtual()).map(|c| &c.name).collect();
    for source in [false, true] {
        let vals: Vec<Vec<f64>> = clocks
            .iter()
            .filter(|c| source || clock_is_ideal(sdc, &ideal, c))
            .map(|c| per.get(&(source, c.to_string())).cloned().unwrap_or_default())
            .collect();
        let first = vals.first().cloned().unwrap_or_default();
        if vals.iter().any(|v| v != &first) || first.windows(2).any(|w| w[0] != w[1]) {
            why.push(format!("{} latency differs between clocks or edges", if source { "source" } else { "network" }));
        }
    }
    // an I/O delay that says it includes a clock's latency is modelled (`IoDelaySpec::value`)
    (!why.is_empty()).then(|| format!("clock latency not modelled where it does not cancel: {}", why.join("; ")))
}

#[cfg(test)]
mod every_port_but {
    use super::*;

    /// Reference rule (`lsearch -not -exact` drops the elements EQUAL to the pattern, a one-port
    /// `[get_ports P]` handle; observed 2026-10-31: the excluded input starts no path): the delay is
    /// on every input but that one, and a later per-port delay still wins on its port. Read as
    /// named ports it was on the excluded port only.
    #[test]
    fn an_every_input_but_delay_is_on_every_other_input() {
        let sdc = crate::sdc::Sdc::parse(
            "create_clock -name clk -period 1 [get_ports clk]\n\
             set_input_delay 0.4 -clock clk [lsearch -inline -all -not -exact [all_inputs] [get_ports a]]\n\
             set_input_delay 0.2 -clock clk [get_ports b]\n\
             set_output_delay 0.3 -clock clk [lsearch -inline -all -not -exact [all_outputs] [get_ports y]]\n",
        )
        .unwrap();
        let mut job = StaJob::parse("design: t\nnetlist: t.v\nlib: t.lib\nclock: clk 1.0\n", ".").unwrap();
        merge_sdc_into(&sdc, &mut job);
        assert_eq!([job.input_delay_for("a"), job.input_delay_for("b"), job.input_delay_for("c")], [None, Some(0.2), Some(0.4)]);
        assert_eq!([job.output_delay_declared_for("y"), job.output_delay_declared_for("z")], [false, true]);
        assert_eq!(job.output_delay_for("z"), 0.3);
    }
}

#[cfg(test)]
mod clock_latency_rule {
    use super::*;

    /// Reference rule: a clock's latency is on both the launch and the capture side, so on one
    /// clock it cancels — the I/O delays are not shifted by it (measured: every slack unchanged).
    #[test]
    fn latency_on_one_clock_moves_no_io_delay() {
        let sdc = crate::sdc::Sdc::parse(
            "create_clock -name clk -period 1 [get_ports clk]\n\
             set_input_delay 0.2 -clock clk [get_ports a]\n\
             set_output_delay 0.3 -clock clk [get_ports y]\n\
             set_clock_latency 0.5 [get_clocks clk]\n\
             set_clock_latency -source 0.4 [get_clocks clk]\n",
        )
        .unwrap();
        let mut job = StaJob::parse("design: t\nnetlist: t.v\nlib: t.lib\nclock: clk 1.0\n", ".").unwrap();
        merge_sdc_into(&sdc, &mut job);
        assert_eq!(job.input_delay_for("a"), Some(0.2));
        assert_eq!(job.output_delay_for("y"), 0.3);
        assert!(latency_not_modelled(&sdc).is_none());
    }

    /// Where it does not cancel, the run is told.
    #[test]
    fn latency_that_does_not_cancel_is_named() {
        let two = "create_clock -name a -period 1 [get_ports ca]\ncreate_clock -name b -period 1 [get_ports cb]\n";
        let differ = crate::sdc::Sdc::parse(&format!("{two}set_clock_latency 0.5 [get_clocks a]\n")).unwrap();
        assert!(latency_not_modelled(&differ).unwrap().contains("network latency differs"));
        let same = crate::sdc::Sdc::parse(&format!("{two}set_clock_latency 0.5 [get_clocks {{a b}}]\n")).unwrap();
        assert!(latency_not_modelled(&same).is_none());
        let pin = crate::sdc::Sdc::parse(&format!("{two}set_clock_latency 0.5 [get_pins r1/CK]\n")).unwrap();
        assert!(latency_not_modelled(&pin).unwrap().contains("pin or port"));
    }

    /// Reference rule (`Search::inputDelayClkArrival`; `PathEnd::checkTgtClkDelay` on an ideal
    /// target clock): an I/O delay's clock edge carries that clock's source latency, and its network
    /// latency when the clock is ideal, as a virtual clock is. Against a propagated register clock
    /// with no latency it does not cancel: an input arrives 1.05 later and an output is required
    /// 1.05 later. An input reads its analysis's latency (min 0.3 / max 0.5), an output its target
    /// clock's, the other analysis's (setup: min). Measured on CoralNPU: the reference's input hold
    /// arrival is exactly the latency later than this timer's was.
    #[test]
    fn a_virtual_clock_latency_moves_its_io_delays() {
        let sdc = crate::sdc::Sdc::parse(
            "create_clock -name clk -period 5 [get_ports clk]\n\
             set_propagated_clock [get_clocks clk]\n\
             create_clock -name vclk -period 5\n\
             set_clock_latency 1.05 [get_clocks vclk]\n\
             set_input_delay 0.25 -clock vclk [get_ports a]\n\
             set_output_delay 0.5 -clock vclk [get_ports y]\n\
             create_clock -name v2 -period 5\n\
             set_clock_latency -min 0.3 [get_clocks v2]\n\
             set_clock_latency -max 0.5 [get_clocks v2]\n\
             set_input_delay 0.25 -clock v2 [get_ports b]\n\
             set_output_delay 0.5 -clock v2 [get_ports z]\n",
        )
        .unwrap();
        assert_eq!(register_latency(&sdc), Some(0.0));
        let mut job = StaJob::parse("design: t\nnetlist: t.v\nlib: t.lib\nclock: clk 5.0\n", ".").unwrap();
        merge_sdc_into(&sdc, &mut job);
        let v = |list: &[IoDelaySpec], clk: &str| list.iter().find(|d| d.clock.as_deref() == Some(clk)).unwrap().value;
        assert_eq!(v(&job.io_input_delays, "vclk"), [[0.25 + 1.05; 2]; 2]);
        assert_eq!(v(&job.io_output_delays, "vclk"), [[0.5 + (0.0 - 1.05); 2]; 2]);
        assert_eq!(v(&job.io_input_delays, "v2"), [[0.25 + 0.3; 2], [0.25 + 0.5; 2]]);
        assert_eq!(v(&job.io_output_delays, "v2"), [[0.5 + (0.0 - 0.5); 2], [0.5 + (0.0 - 0.3); 2]]);
        assert!(latency_not_modelled(&sdc).is_none());
    }
}

/// Commands the SDC reader lists as not modelled that this timer DOES model: ideal versus
/// propagated clocks (`ideal_clocks`), the ideal clock's transition, input drives, and logic
/// constants (`crate::sim`; an object it cannot resolve is warned of at analysis).
/// Every command the constraint file holds that can move a slack and that this timer does not
/// apply, one line per kind with its count, in the reader's first-seen order: what the reader
/// itself did not apply ([`Sdc::not_applied`]: refused, a query not evaluated, not modelled) and
/// what it kept and wrote back for a consumer to apply ([`Sdc::kept_not_applied`]: a clock
/// sense, `group_path`, `set_clock_gating_check`, …) — less what this timer applies
/// ([`MODELLED_HERE`]). Each is a warning (`STA-SDC-NOT-APPLIED`): a constraint left out is a hole
/// in the timing, and saying so is the only thing that keeps a clean report honest.
///
/// [`Sdc::not_applied`]: crate::sdc::Sdc::not_applied
/// [`Sdc::kept_not_applied`]: crate::sdc::Sdc::kept_not_applied
pub fn not_applied_warnings(sdc: &crate::sdc::Sdc) -> Vec<String> {
    let times = |n: usize| if n == 1 { String::new() } else { format!(" ({n} commands)") };
    let here = |c: &str| MODELLED_HERE.contains(&c);
    let mut out = Vec::new();
    for n in sdc.not_applied().into_iter().filter(|n| n.affects_timing && !here(&n.command)) {
        out.push(format!("`{}`{}: {}", n.command, times(n.count), n.why));
    }
    // What the reader kept for a consumer, and what it keeps for ANOTHER timer that applies it
    // (`APPLIED_ELSEWHERE`, so the reader no longer lists it as kept-not-applied) — together in
    // the reader's first-seen order.
    let mut kept: Vec<(usize, String, usize)> = sdc
        .kept_not_applied()
        .into_iter()
        .filter(|k| k.affects_timing && !here(&k.command))
        .enumerate()
        .map(|(i, k)| (sdc.ignored.iter().position(|c| *c == k.command).unwrap_or(sdc.ignored.len() + i), k.command, k.count))
        .collect();
    for cmd in APPLIED_ELSEWHERE {
        let n = sdc.ignored.iter().filter(|c| c.as_str() == *cmd).count();
        let listed = kept.iter().any(|(_, c, _)| c == cmd);
        if let (false, true, Some(at)) = (listed, n > 0, sdc.ignored.iter().position(|c| c.as_str() == *cmd)) {
            kept.push((at, (*cmd).to_string(), n));
        }
    }
    kept.sort_by_key(|(at, _, _)| *at);
    for (_, cmd, n) in kept {
        out.push(format!("`{cmd}`{}: kept and written back; not applied by this timer", times(n)));
    }
    for (cmd, n, why) in modelled_not_applied(sdc) {
        out.push(format!("`{cmd}`{}: {why}", times(n)));
    }
    out
}

/// What the reader MODELS that this timer does not apply: carried in its own record, so neither
/// [`Sdc::not_applied`] nor [`Sdc::kept_not_applied`] lists it, and read here only in part or not
/// at all. `(command, count, why)`, each kind once, when there is one:
///
/// - `set_max_delay` / `set_min_delay` (`Sdc::path_delays`) with a `-through`, one edge only, or an
///   object this timer does not match (`crate::exc::unmatchable_delay`);
/// - `set_timing_derate` scoped to objects, a delay or check kind, clock or data paths, or an edge
///   (`Sdc::derates`): only a design-wide derate is applied (one with `-min` / `-max` is a kept
///   option, already reported);
/// - `set_clock_uncertainty` between clocks (`-from` / `-to`, `Sdc::uncertainties`): only the
///   uncertainty on clocks and pins is applied;
/// - `set_load` on a net, `-min` only, or `-wire_load` (`Sdc::env`): only a port pin load is;
/// - the design-rule limits (`set_max_transition`, `set_max_capacitance`, `set_max_fanout`): read,
///   and not checked here.
///
/// [`Sdc::not_applied`]: crate::sdc::Sdc::not_applied
/// [`Sdc::kept_not_applied`]: crate::sdc::Sdc::kept_not_applied
pub(crate) fn modelled_not_applied(sdc: &crate::sdc::Sdc) -> Vec<(&'static str, usize, &'static str)> {
    let mut out = Vec::new();
    let mut add = |cmd: &'static str, n: usize, why: &'static str| {
        if n > 0 {
            out.push((cmd, n, why));
        }
    };
    let clocks: Vec<&str> = sdc.clocks.iter().map(|c| c.name.as_str()).collect();
    let left = |max: bool| sdc.path_delays.iter().filter(|d| d.max == max && crate::exc::unmatchable_delay(d, &clocks).is_some()).count();
    add("set_max_delay", left(true), "with a -through, one edge only, no number, or an object this timer does not match; not applied");
    add("set_min_delay", left(false), "with a -through, one edge only, no number, or an object this timer does not match; not applied");
    const SCOPES: [&str; 7] = ["-cell_delay", "-net_delay", "-cell_check", "-data", "-clock", "-rise", "-fall"];
    let has = |flags: &[String], f: &str| flags.iter().any(|x| x == f);
    let scoped = sdc
        .derates
        .iter()
        .filter(|d| !has(&d.flags, "-min") && !has(&d.flags, "-max"))
        .filter(|d| !d.objects.is_empty() || SCOPES.iter().any(|f| has(&d.flags, f)))
        .count();
    add("set_timing_derate", scoped, "scoped (objects, a delay or check kind, clock or data, an edge); not applied by this timer, which applies a design-wide derate only");
    let between = sdc.uncertainties.iter().filter(|u| !u.from.is_empty() || !u.to.is_empty()).count();
    add("set_clock_uncertainty", between, "between clocks (-from / -to); not applied by this timer, which applies the uncertainty on clocks only");
    let loads = sdc
        .env
        .iter()
        .filter(|e| e.cmd == "set_load")
        .filter(|e| e.accessor == "get_nets" || (has(&e.flags, "-min") && !has(&e.flags, "-max")) || (has(&e.flags, "-wire_load") && !has(&e.flags, "-pin_load")))
        .count();
    add("set_load", loads, "on a net, -min only, or -wire_load; not applied by this timer, which applies a port pin load only");
    add("set_max_transition", sdc.max_transition.is_some() as usize + sdc.max_transition_objects.len(), "a design-rule limit; read, not checked by this timer");
    add("set_max_capacitance", sdc.max_capacitance.is_some() as usize + sdc.max_capacitance_objects.len(), "a design-rule limit; read, not checked by this timer");
    add("set_max_fanout", sdc.max_fanout.is_some() as usize + sdc.max_fanout_objects.len(), "a design-rule limit; read, not checked by this timer");
    out
}

/// Commands the reader keeps as written that another of our timers applies, and this one does
/// not: `group_path` (the `sta` timer's path groups). The reader's registry calls them applied, so
/// [`Sdc::kept_not_applied`] no longer lists them; this timer still warns of each.
///
/// [`Sdc::kept_not_applied`]: crate::sdc::Sdc::kept_not_applied
pub const APPLIED_ELSEWHERE: &[&str] = &["group_path"];

pub const MODELLED_HERE: &[&str] = &[
    "set_propagated_clock",
    "set_clock_transition",
    "set_driving_cell",
    "set_case_analysis",
    "set_logic_zero",
    "set_logic_one",
    "set_logic_dc",
    "set_disable_timing",
    "unset_disable_timing",
    "set_data_check",
    "unset_data_check",
    "set_max_time_borrow",
    "set_max_delay",
    "set_min_delay",
];

/// The SDC's ideal clocks — every clock with a source that no `set_propagated_clock` names (by
/// clock, `[all_clocks]`, or its source port / pin) — with its `set_clock_transition` per edge
/// (0 when none; a `-min`-only value is not the late slew).
pub fn ideal_clocks(sdc: &crate::sdc::Sdc) -> std::collections::BTreeMap<String, [f64; 2]> {
    let propagated = |c: &crate::sdc::SdcClock| {
        sdc.propagated.iter().flat_map(|o| o.names.iter()).any(|n| n == "all_clocks" || n == "*" || *n == c.name || c.sources.contains(n))
    };
    let mut out = std::collections::BTreeMap::new();
    for c in sdc.clocks.iter().filter(|c| !c.sources.is_empty() && !propagated(c)) {
        let mut slew = [0.0f64; 2];
        for t in sdc.clock_transitions.iter().filter(|t| t.objects.iter().any(|o| o == "all_clocks" || o == "*" || *o == c.name)) {
            if t.flags.iter().any(|f| f == "-min") && !t.flags.iter().any(|f| f == "-max") {
                continue;
            }
            let (rise, fall) = (!t.flags.iter().any(|f| f == "-fall"), !t.flags.iter().any(|f| f == "-rise"));
            if rise {
                slew[0] = t.value;
            }
            if fall {
                slew[1] = t.value;
            }
        }
        for s in &c.sources {
            out.insert(s.clone(), slew);
        }
    }
    out
}

#[cfg(test)]
mod ideal_clock_rule {
    use super::*;

    /// Reference rule: an SDC clock is IDEAL unless `set_propagated_clock` names it; its
    /// `set_clock_transition` is its slew at the register clock pins. Measured on a two-flop
    /// sky130 design: ideal WNS 0.401970 / WHS 0.231933 and propagated 0.394806 / 0.229312, both
    /// equal to the reference; before this every clock was propagated.
    #[test]
    fn a_clock_is_ideal_unless_propagated() {
        let base = "create_clock -name a -period 1 [get_ports ca]\ncreate_clock -name b -period 1 [get_ports cb]\n";
        let s = crate::sdc::Sdc::parse(&format!("{base}set_clock_transition -rise 0.04 [get_clocks a]\nset_clock_transition -fall 0.03 [get_clocks a]\nset_propagated_clock [get_clocks b]\n")).unwrap();
        let ideal = ideal_clocks(&s);
        assert_eq!(ideal.keys().collect::<Vec<_>>(), vec!["ca"]);
        assert_eq!(ideal["ca"], [0.04, 0.03]);
        let all = crate::sdc::Sdc::parse(&format!("{base}set_propagated_clock [all_clocks]\n")).unwrap();
        assert!(ideal_clocks(&all).is_empty());
    }
}

#[cfg(test)]
mod io_delay_rule {

    /// Every timing command the file holds that this timer does not apply is a warning, with its
    /// count: refused or not modelled by the reader, or kept for a consumer (a clock sense,
    /// `group_path`). One this timer applies (`set_disable_timing`, `set_data_check`) and one that
    /// moves no slack (`set_max_area` kept, `set_dont_touch` read past) is not.
    #[test]
    fn every_timing_command_not_applied_is_a_warning_with_its_count() {
        let sdc = crate::sdc::Sdc::parse(
            "create_clock -name c -period 2 [get_ports clk]\n\
             set_sense -stop_propagation [get_pins r0/Q]\nset_sense -stop_propagation [get_pins r1/Q]\n\
             set_clock_sense -positive [get_pins r2/Q]\ngroup_path -name g -to [get_ports y]\n\
             set_sense -type data -positive [get_pins r3/Q]\n\
             set_disable_timing [get_cells u1]\nset_data_check -from [get_pins r/D] -to [get_pins s/D] 0.1\nset_max_area 0\nset_dont_touch [get_cells u1]\n",
        )
        .unwrap();
        let w = not_applied_warnings(&sdc);
        assert_eq!(
            w,
            [
                "`set_sense`: rejected: -type data is not modelled (the reference timer does not apply it either, its Warning 413); not applied",
                "`set_sense` (2 commands): kept and written back; not applied by this timer",
                "`set_clock_sense`: kept and written back; not applied by this timer",
                "`group_path`: kept and written back; not applied by this timer",
            ]
        );
    }

    /// What the reader models in a record of its own and this timer does not apply is a warning
    /// too, with its count: path delays, a scoped derate, an inter-clock uncertainty, a net load,
    /// the design-rule limits. What it applies (a design-wide derate, a clock's uncertainty, a
    /// port load) is not.
    #[test]
    fn what_the_reader_models_and_this_timer_does_not_apply_is_a_warning() {
        let sdc = crate::sdc::Sdc::parse(
            "create_clock -name c -period 2 [get_ports clk]
create_clock -name d -period 3 [get_ports clk2]
             set_max_delay 1 -to [get_ports y]
set_max_delay 1 -through [get_pins g/Y] -to [get_ports z]
set_min_delay 0.1 -to [get_ports y]
             set_timing_derate -late 1.05
set_timing_derate -late -cell_delay 1.1
             set_clock_uncertainty 0.1 [get_clocks c]
set_clock_uncertainty -from c -to d 0.2
             set_load 0.1 [get_ports y]
set_load 0.2 [get_nets n1]
             set_max_transition 0.5 [current_design]
set_max_fanout 8 [current_design]
set_max_capacitance 0.2 [get_ports y]
",
        )
        .unwrap();
        assert_eq!(
            not_applied_warnings(&sdc),
            [
                "`set_max_delay`: with a -through, one edge only, no number, or an object this timer does not match; not applied",
                "`set_timing_derate`: scoped (objects, a delay or check kind, clock or data, an edge); not applied by this timer, which applies a design-wide derate only",
                "`set_clock_uncertainty`: between clocks (-from / -to); not applied by this timer, which applies the uncertainty on clocks only",
                "`set_load`: on a net, -min only, or -wire_load; not applied by this timer, which applies a port pin load only",
                "`set_max_transition`: a design-rule limit; read, not checked by this timer",
                "`set_max_capacitance`: a design-rule limit; read, not checked by this timer",
                "`set_max_fanout`: a design-rule limit; read, not checked by this timer",
            ]
        );
    }

    use super::*;

    fn job_of(sdc: &str) -> StaJob {
        let sdc = crate::sdc::Sdc::parse(&format!(
            "create_clock -name a -period 1 [get_ports ca]\ncreate_clock -name b -period 2 [get_ports cb]\n{sdc}"
        ))
        .unwrap();
        let mut job = StaJob::parse("design: t\nnetlist: t.v\nlib: t.lib\nclock: ca 1.0\n", ".").unwrap();
        merge_sdc_into(&sdc, &mut job);
        job
    }

    /// Reference rule (`Sdc::setInputDelay`, one delay per port and clock edge): without
    /// `-add_delay` a command replaces the port's delays on other clock edges and sets only the
    /// slots it names (`-max` then `-min` keep both); with it, a second clock edge is kept beside
    /// the first.
    #[test]
    fn a_delay_replaces_other_edges_unless_added() {
        let j = job_of(
            "set_input_delay -max 0.3 -clock a [get_ports d]\nset_input_delay -min 0.1 -clock a [get_ports d]\n\
             set_input_delay 0.2 -clock a [get_ports e]\nset_input_delay 0.5 -clock b [get_ports e]\n\
             set_input_delay 0.2 -clock a [get_ports f]\nset_input_delay 0.3 -clock a -clock_fall -add_delay [get_ports f]\n",
        );
        let d = j.input_delays_for("d");
        assert_eq!(d.len(), 1);
        assert_eq!(d[0].value, [[Some(0.1); 2], [Some(0.3); 2]]);
        let e = j.input_delays_for("e");
        assert_eq!((e.len(), e[0].clock.as_deref()), (1, Some("b")), "{e:?}");
        let f = j.input_delays_for("f");
        assert_eq!(f.iter().map(|x| x.clock_fall).collect::<Vec<_>>(), [false, true]);
        assert_eq!(j.input_delays_for("g"), Vec::new(), "no delay: unconstrained");
    }

    /// Reference rule (`RiseFallMinMax`): `-rise` / `-fall` set one data edge; the other edge has
    /// no arrival (no requirement at an output).
    #[test]
    fn a_rise_only_delay_leaves_the_fall_unset() {
        let j = job_of("set_output_delay -fall 0.3 -clock a [get_ports y]\n");
        assert_eq!(j.output_delays_for("y")[0].value, [[None, Some(0.3)], [None, Some(0.3)]]);
    }

    /// Reference rule (`Search::inputDelayClkArrival`): an input arrival includes the clock's
    /// source latency unless `-source_latency_included`, and an IDEAL clock's network latency
    /// unless `-network_latency_included`. This timer leaves a latency that is on both sides of a
    /// path out of both, so a delay that includes it is that latency earlier (an output's, later).
    /// Measured on sky130 with 0.3 network latency on an ideal clock: input hold and output setup
    /// both 0.3 worse, as here.
    #[test]
    fn a_delay_that_includes_latency_takes_it_out() {
        let j = job_of(
            "set_clock_latency 0.3 [get_clocks a]\nset_clock_latency -source 0.25 [get_clocks a]\n\
             set_input_delay 0.2 -clock a -network_latency_included [get_ports d]\n\
             set_input_delay 0.2 -clock a -source_latency_included [get_ports e]\n\
             set_output_delay 0.3 -clock a -network_latency_included [get_ports y]\n",
        );
        assert!((j.input_delay_for("d").unwrap() - -0.1).abs() < 1e-12);
        assert!((j.input_delay_for("e").unwrap() - -0.05).abs() < 1e-12);
        assert!((j.output_delay_for("y") - 0.6).abs() < 1e-12);
    }
}

#[cfg(test)]
mod input_slew_default_rule {
    /// Rule (the reference): an input port carries no transition until `set_input_transition`
    /// gives one, so its slew is 0. A `.sta` job that leaves `input_slew` out must time the same:
    /// a 0.05 default once moved every register clock arrival of a CoralNPU job by about 0.02 ps.
    #[test]
    fn an_unset_input_slew_is_zero_as_in_the_reference() {
        let job = super::StaJob::parse("design: d\nnetlist: d.v\nlib: d.lib\nclock: clk 1.0\n", ".").unwrap();
        assert_eq!(job.input_slew, 0.0);
        assert_eq!(job.input_slew_for("clk", true), [[0.0; 2]; 2]);
        let set = super::StaJob::parse("design: d\nnetlist: d.v\nlib: d.lib\nclock: clk 1.0\ninput_slew: 0.05\n", ".").unwrap();
        assert_eq!(set.input_slew, 0.05);
    }
}
