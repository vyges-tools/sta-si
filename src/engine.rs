//! STA engine wiring: job → netlist + merged Liberty → analyze → report text.
//!
//! Files in / report out; no subprocess (v0 is fully self-contained). OpenSTA
//! is the correlation baseline this engine is checked against, not a runtime
//! dependency — so `analyze_job` runs anywhere.

use crate::job::StaJob;
use crate::liberty::Lib;
use crate::netlist;
use crate::spef::Spef;
use crate::sta::{self, StaError, TimingReport};
use crate::yosys_json;

const DEMO_LIB: &str = r#"
library (demo) {
  lu_table_template (t) { variable_1 : input_net_transition; variable_2 : total_output_net_capacitance; }
  delay_model : table_lookup;
  cell (INV) {
    pin (A) { direction : input; capacitance : 0.0015; }
    pin (Y) {
      direction : output;
      timing () {
        related_pin : "A";
        timing_sense : negative_unate;
        cell_rise (t)       { index_1 ("0.01, 0.08"); index_2 ("0.001, 0.01"); values ( "0.08, 0.20", "0.12, 0.28" ); }
        cell_fall (t)       { index_1 ("0.01, 0.08"); index_2 ("0.001, 0.01"); values ( "0.07, 0.18", "0.11, 0.26" ); }
        rise_transition (t) { index_1 ("0.01, 0.08"); index_2 ("0.001, 0.01"); values ( "0.03, 0.09", "0.04, 0.11" ); }
        fall_transition (t) { index_1 ("0.01, 0.08"); index_2 ("0.001, 0.01"); values ( "0.03, 0.08", "0.04, 0.10" ); }
      }
    }
  }
}
"#;

const DEMO_NETLIST: &str = r#"
module top ( a, y );
  input a;
  output y;
  wire n1;
  INV u1 ( .A(a),  .Y(n1) );
  INV u2 ( .A(n1), .Y(y)  );
endmodule
"#;

/// A built-in 2-inverter design analyzed offline (for `demo`).
pub fn demo() -> (StaJob, TimingReport) {
    let job = StaJob {
        rc_model: "elmore".into(),
        design: "demo".into(),
        netlist: "(builtin)".into(),
        libs: vec!["(builtin)".into()],
        spef: None,
        spef_more: Vec::new(),
        clock_port: "clk".into(),
        period_ns: 1.0,
        clocks: vec![],
        input_slew: 0.02,
        input_slews: Vec::new(),
        output_load: 0.005,
        input_delay: 0.0,
        input_delay_declared: true,
        output_delay: 0.0,
        output_delay_declared: true,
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
        late_derate: 1.0,
        early_derate: 1.0,
        pocv_sigma: 0.0,
        pocv_n: 3.0,
        aocv_late: vec![],
        aocv_early: vec![],
        miller: 2.0,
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
        sdc: None,
        metadata: None,
        base_dir: String::new(),
    };
    let rep = analyze_inputs(DEMO_NETLIST, DEMO_LIB, &job).unwrap_or(TimingReport {
        wns: f64::INFINITY,
        tns: 0.0,
        endpoints: 0,
        worst_endpoint: String::new(),
        worst_path: Vec::new(),
        whs: f64::INFINITY,
        ths: 0.0,
        hold_endpoints: 0,
        worst_hold_endpoint: String::new(),
        worst_hold_path: Vec::new(),
        hold_slacks: Vec::new(),
        pba_wns: None,
        units: Default::default(),
        check_paths: Vec::new(),
        latch_borrow: Vec::new(),
    });
    (job, rep)
}

/// Load the job's netlist + (merged) Liberty and run STA.
pub fn analyze_job(job: &StaJob) -> Result<TimingReport, StaError> {
    analyze_job_opts(job, crate::liberty::LibOpts::default())
}

/// Like [`analyze_job`] but with explicit Liberty load options — e.g. `skip_ccs`
/// Load a gate-level netlist, choosing the reader from the file extension.
///
/// `.json` is a **Yosys** netlist (`write_json`), anything else is structural Verilog. Both
/// readers come from `vyges-loom` and return the same `Netlist`, so everything downstream —
/// timing, SI, SDF — is identical whichever way the design arrived.
///
/// This matters because Yosys is how most open flows produce a gate-level netlist in the first
/// place: `write_json` is a first-class output, and taking it directly avoids a Verilog
/// write/re-parse round trip (and the dialect drift that comes with it).
///
/// ⛔ **A hierarchical Verilog netlist is FLATTENED.** Its top alone holds only the top's own
/// instances; the cells inside its module instances were never timed. When the top instantiates
/// a module the file defines, the whole design is flattened (`CompactDesign::flatten`: names
/// joined with `/`, child-port nets merged with the parent's) and that is what is timed; an
/// `STA-FLATTEN` event says so, with anything the flattening found.
pub fn load_netlist(path: &str) -> Result<crate::netlist::Netlist, StaError> {
    let parse = |e: netlist::NetlistError| StaError::Parse(e.to_string());
    if std::path::Path::new(path)
        .extension()
        .is_some_and(|e| e.eq_ignore_ascii_case("json"))
    {
        return yosys_json::load(path).map_err(parse);
    }
    let all = netlist::load_compact(path).map_err(parse)?;
    let top = all.top();
    if !top.insts.iter().any(|x| all.module(all.str(x.cell)).is_some()) {
        return Ok(all.top_netlist());
    }
    // the Liberty is not loaded yet, so cells are not checked here: the netlist coverage event
    // (`STA-NETLIST`) reports the cells no library defines
    let (flat, rep) = all.flatten(&netlist::FlattenOptions::default());
    let mut msg = format!(
        "hierarchical netlist flattened from top {}: {} module instance(s) expanded into {} leaf instance(s)",
        rep.top, rep.expanded, rep.leaves
    );
    let notes: Vec<String> = [
        (!rep.recursive.is_empty()).then(|| format!("recursive module(s) kept as leaves: {}", rep.recursive.join(", "))),
        (rep.unconnected_child_ports > 0)
            .then(|| format!("{} child port bit(s) left unconnected by the parent", rep.unconnected_child_ports)),
        (rep.constant_conflicts > 0).then(|| format!("{} net(s) tied to both 0 and 1", rep.constant_conflicts)),
    ]
    .into_iter()
    .flatten()
    .collect();
    let attention = !notes.is_empty();
    if attention {
        msg.push_str(&format!("; {}", notes.join("; ")));
    }
    let sev = if attention { vyges_events::Severity::Warn } else { vyges_events::Severity::Info };
    vyges_events::emit(&vyges_events::Event::new("vyges-sta-si", sev, msg).with_code("STA-FLATTEN"));
    Ok(flat.top_netlist())
}

/// Report how much of the design the parasitics actually cover.
///
/// A SPEF that reads without error but matches no net is indistinguishable, from the outside,
/// from having no SPEF at all: the run reports success and prints a plausible WNS, and the only
/// way to notice is to run twice and see that nothing moved. That failure has happened here —
/// a reader that resolved only `*NAME_MAP`-indexed names silently discarded a 1.3 GB literally
/// named file, and it took a benchmark run to find. This makes it announce itself.
///
/// Coverage is nets-matched over nets-in-the-design, because that is the number a user can act
/// on; the file's own net count is reported alongside so "we read nothing" and "we read plenty
/// and none of it is yours" are distinguishable.
fn emit_spef_coverage(job: &StaJob, nl: &netlist::Netlist, spef: &crate::spef::CompactSpef) {
    use vyges_events::{Event, Severity};
    let (attention, msg) = spef_verdict(&coverage::spef_compact(nl, spef));
    let sev = if attention {
        Severity::Warn
    } else {
        Severity::Info
    };
    let mut ev = Event::new("vyges-sta-si", sev, msg).with_code("STA-SPEF");
    if !job.clock_port.is_empty() {
        ev = ev.with_objects(vec![format!("clock:{}", job.clock_port)]);
    }
    vyges_events::emit(&ev);
}

/// for `--liberty-nldm-only`. CCS pruning is a load-time choice (not job state), so
/// it is a parameter here rather than a field on [`StaJob`].
pub fn analyze_job_opts(
    job: &StaJob,
    lib_opts: crate::liberty::LibOpts,
) -> Result<TimingReport, StaError> {
    let (nl, lib, spef) = load_inputs_compact(job, lib_opts)?;
    emit_input_coverage(job, &nl, &lib);
    if let Some(s) = spef.as_ref() {
        emit_spef_coverage(job, &nl, s);
    }
    sta::analyze_compact(&nl, &lib, job, spef.as_ref())
}

/// [`load_inputs`] with the SPEF in its analysis form, for a caller that only times it
/// ([`Timer::build_compact`](crate::sta::Timer::build_compact)).
pub fn load_inputs_compact(
    job: &StaJob,
    lib_opts: crate::liberty::LibOpts,
) -> Result<(crate::netlist::Netlist, Lib, Option<crate::spef::CompactSpef>), StaError> {
    // the reference's readers, one stage line each with VYGES_STAGE_TIMES=1
    let stage = crate::debug::stage("readVerilog");
    let nl = load_netlist(&job.resolve(&job.netlist))?;
    drop(stage);
    let stage = crate::debug::stage("readLiberty");
    let lib = load_libs(job, lib_opts)?;
    drop(stage);
    let _stage = crate::debug::stage("readSpef");
    let spef = match &job.spef {
        Some(p) => Some(load_spef_compact(p, job, &nl)?),
        None => None,
    };
    Ok((nl, lib, spef))
}

/// The job's netlist, libraries (one, by [`load_libs`]) and SPEF (in the netlist's net names),
/// read as the timer reads them. ⛔ Every engine that builds a [`Timer`](crate::sta::Timer) from a
/// job reads through here: four repair engines each had their own loop, which merged libraries
/// without their units (last cell winning) and joined the SPEF without the netlist's aliases.
pub fn load_inputs(
    job: &StaJob,
    lib_opts: crate::liberty::LibOpts,
) -> Result<(crate::netlist::Netlist, Lib, Option<Spef>), StaError> {
    let nl = load_netlist(&job.resolve(&job.netlist))?;
    let lib = load_libs(job, lib_opts)?;
    let spef = match &job.spef {
        Some(p) => Some(load_spef(p, job, &nl)?),
        None => None,
    };
    Ok((nl, lib, spef))
}

/// The job's libraries as one, as the reference reads them: the FIRST library's units (every
/// value is reported, and every SDC value read, in them), thresholds and voltage; each later
/// library put in those units; a cell from the first library that holds it (`link_path *`).
///
/// ⛔ Each library was taken as nanoseconds and picofarads, later ones overriding earlier cells and
/// none supplying its thresholds: a picosecond library beside a nanosecond one was timed 1000x
/// off, silently. A later library whose thresholds differ keeps them on its cells
/// (`Cell::thresholds`): each driver is timed at its own, each load converted to its own.
pub fn load_libs(job: &StaJob, opts: crate::liberty::LibOpts) -> Result<Lib, StaError> {
    let mut lib: Option<Lib> = None;
    for l in &job.libs {
        let one = Lib::load_opts(&job.resolve(l), opts).map_err(|e| StaError::Parse(e.to_string()))?;
        match lib.as_mut() {
            None => lib = Some(one),
            Some(first) => {
                if one.thresholds != first.thresholds {
                    let msg = format!("{l}: its slew and delay thresholds differ from the first library's; its cells are timed at their own, and ports at the first library's");
                    vyges_events::emit(&vyges_events::Event::new("vyges-sta-si", vyges_events::Severity::Info, msg).with_code("STA-LIB-THRESHOLDS"));
                }
                first.merge(one);
            }
        }
    }
    match lib {
        Some(l) if !l.cells.is_empty() => Ok(l),
        _ => Err(StaError::Parse("no cells in any .lib".into())),
    }
}

/// Read a SPEF and put it into the netlist's own spelling of net names.
///
/// ⛔ **The two files can name the same net differently and nothing complains.** The Verilog reader
/// reports a net tied to a port by `assign port = net;` under the PORT's name; OpenROAD's SPEF for
/// a routed sky130 block names it by the local wire. Every such net was looked up, missed and timed
/// as **ideal wire** — 53 nets and 147 coupling references on that block, showing up only as
/// optimistic slack. The rename happens HERE, before anything reads the file, so every consumer
/// (timing, SI, SDF) joins on the same names rather than each having to remember.
fn load_spef(path: &str, job: &StaJob, nl: &netlist::Netlist) -> Result<Spef, StaError> {
    let mut spef = Spef::load(&job.resolve(path)).map_err(|e| StaError::Parse(e.to_string()))?;
    spef.rename_to_design(nl);
    for (more, replace) in &job.spef_more {
        let mut m = Spef::load(&job.resolve(more)).map_err(|e| StaError::Parse(e.to_string()))?;
        m.rename_to_design(nl);
        add_spef(&mut spef, m, *replace);
    }
    Ok(spef)
}

/// A later `read_spef` of `more` into `base`, as the reference reads it (OpenSTA f2e10f1 / 5769fb8 /
/// e80acc7, in the f11b4276 pin; `SpefReader::dspfBegin`): a net `base` lacks is added; a net it
/// has is ADDED TO — its network found, the new file's caps and resistors added on the same named
/// nodes (`ensureParasiticNode`; a node's grounded caps sum), its pins joined — unless `replace`
/// (`-replace`), which clears that net's network first (`clearParasiticNetwork`). A net the new file
/// does not name keeps its parasitics either way.
pub fn add_spef(base: &mut Spef, more: Spef, replace: bool) {
    base.skipped += more.skipped;
    base.unresolved += more.unresolved;
    base.triplets |= more.triplets;
    base.reduced += more.reduced;
    base.pnets += more.pnets;
    for (name, rc) in more.nets {
        let Some(b) = base.nets.get_mut(&name) else {
            base.nets.insert(name, rc);
            continue;
        };
        if replace {
            *b = rc;
            continue;
        }
        b.cap_ff += rc.cap_ff;
        b.res_ohm += rc.res_ohm;
        b.coupling_ff += rc.coupling_ff;
        for (agg, cc) in rc.coupling {
            match b.coupling.iter_mut().find(|(a, _)| *a == agg) {
                Some(e) => e.1 += cc,
                None => b.coupling.push((agg, cc)),
            }
        }
        b.coupling_nodes.extend(rc.coupling_nodes);
        b.ground.extend(rc.ground);
        b.res.extend(rc.res);
        for p in rc.pins {
            if !b.pins.iter().any(|q| q.0 == p.0 && q.1 == p.1) {
                b.pins.push(p);
            }
        }
        for c in rc.conns {
            if !b.conns.iter().any(|q| q.inst == c.inst && q.pin == c.pin && q.is_port == c.is_port) {
                b.conns.push(c);
            }
        }
    }
}

/// [`load_spef`] read straight into the analysis form, renamed the same way, without ever holding
/// the String form (several times the analysis form's size on a large design).
fn load_spef_compact(path: &str, job: &StaJob, nl: &netlist::Netlist) -> Result<crate::spef::CompactSpef, StaError> {
    if !job.spef_more.is_empty() {
        // several reads: merged in the String form, then put in the analysis form
        return Ok(crate::spef::CompactSpef::from_spef(load_spef(path, job, nl)?));
    }
    let (spef, _moved) = crate::spef::load_compact_for_design(&job.resolve(path), nl).map_err(|e| StaError::Parse(e.to_string()))?;
    Ok(spef)
}

/// Emit an SDF back-annotation file for the job's design (loads the same Liberty
/// + netlist + SPEF as [`analyze_job`]).
pub fn sdf_for_job(job: &StaJob) -> Result<String, StaError> {
    sdf_for_job_opts(job, crate::liberty::LibOpts::default())
}

/// Like [`sdf_for_job`] but with explicit Liberty load options (`skip_ccs`).
pub fn sdf_for_job_opts(
    job: &StaJob,
    lib_opts: crate::liberty::LibOpts,
) -> Result<String, StaError> {
    let nl = load_netlist(&job.resolve(&job.netlist))?;
    let lib = load_libs(job, lib_opts)?;
    let spef = match &job.spef {
        Some(p) => Some(std::sync::Arc::new(load_spef_compact(p, job, &nl)?)),
        None => None,
    };
    // Build the timer and emit from IT: the SDF must be a serialization of the analysis,
    // not a second derivation of delay. See the note in `sdf.rs`.
    let t = sta::Timer::build_compact(&nl, &lib, job, spef.clone())?;
    Ok(crate::sdf::emit_compact(&job.design, &nl, &lib, spef.as_deref(), &t))
}

/// Emit the shared Liberty IR (merged across the job's libs) as JSON — the
/// structured intermediate for inspection / MCP (`--emit-liberty-json`). Uses the
/// same loom `Lib` that both the timer and vyges-power consume, so the dump reflects
/// exactly what the analysis sees. `lib_opts` honours `--liberty-nldm-only`.
pub fn liberty_json_for_job(
    job: &StaJob,
    lib_opts: crate::liberty::LibOpts,
) -> Result<String, StaError> {
    let lib = load_libs(job, lib_opts)?;
    Ok(lib.to_json())
}

/// Lint a job's SDC constraints (completeness + consistency) against its netlist.
/// Uses the job's SDC file if present, else the inline `.sta` clock definitions.
pub fn lint_job(job: &StaJob) -> Result<crate::sdclint::LintReport, StaError> {
    let nl = load_netlist(&job.resolve(&job.netlist))?;
    let lib = load_libs(job, crate::liberty::LibOpts::default())?;
    let sdc = match &job.sdc {
        Some(p) => job.load_sdc(p).map_err(StaError::Parse)?,
        None => {
            // no SDC file — lint the inline `.sta` clocks (still catches a bad period,
            // a duplicate, a registered design with no clock at all).
            let mut s = crate::sdc::Sdc::default();
            // entries sharing a name are one clock on several sources
            for (name, source, period) in &job.clocks {
                if let Some(c) = s.clocks.iter_mut().find(|c| &c.name == name) {
                    if !source.is_empty() {
                        c.sources.push(source.clone());
                    }
                    continue;
                }
                s.clocks.push(crate::sdc::SdcClock {
                    name: name.clone(),
                    source: source.clone(),
                    sources: if source.is_empty() { Vec::new() } else { vec![source.clone()] },
                    period: *period,
                    waveform: None,
                    ..Default::default()
                });
            }
            s
        }
    };
    // The IP's declared clock domains, when the job names a metadata file. A missing or
    // unreadable one is not fatal: the linter simply has no declaration to check against, and
    // every other check still runs. Failing the whole lint because an optional input is absent
    // would be a good way to get the lint switched off.
    let meta = match &job.metadata {
        Some(p) => match crate::ipmeta::IpMeta::load(&job.resolve(p)) {
            Ok(m) => Some(m),
            Err(e) => {
                vyges_events::emit(&vyges_events::Event::new("vyges-sta-si", vyges_events::Severity::Warn, format!("{e} — linting without the IP's declared clock domains")).with_code("STA-IPMETA"));
                None
            }
        },
        None => None,
    };
    Ok(crate::sdclint::lint_with_meta(
        &nl,
        &sdc,
        &lib,
        meta.as_ref(),
    ))
}

/// Design could close at least this many× faster than clocked → "over-margined".
const OVER_MARGIN_RATIO: f64 = 1.5;
/// Hold slack (ns) at/below which an endpoint is "hold-critical" — a hold-fixer will pad it.
const HOLD_CRIT_MARGIN_NS: f64 = 0.05;
/// Ignore hold floods below this absolute count (tiny designs are not a burden).
const HOLD_FLOOD_MIN: usize = 8;
/// …and require at least this fraction of hold endpoints to be hold-critical.
const HOLD_FLOOD_FRAC: f64 = 0.10;

/// Timing-health advisory derived from the setup/hold report: the clock the design can
/// actually close at (from the worst setup path), plus an over-margin / hold-flood warning.
///
/// Over-margining a clock (running much slower than the design can close) manufactures
/// hold-critical paths: a post-layout resizer / hold-fixer then floods the design with
/// delay buffers and can hit its buffer budget (e.g. OpenROAD `RSZ-0060`), failing the
/// harden. sta-si can see this at sign-off and warn *before* the harden fails, turning a
/// pass/fail timer into a design-feedback tool (issue #10).
pub struct MarginAdvisory {
    /// Minimum clock period the worst setup path can close at (ns): `period − WNS`.
    pub achievable_ns: f64,
    /// Max frequency at `achievable_ns` (MHz); `None` when the path is ~combinational
    /// (`achievable ≤ 0`) so a finite frequency is not meaningful.
    pub max_freq_mhz: Option<f64>,
    /// Frequency at the target (clocked) period (MHz).
    pub target_freq_mhz: f64,
    /// How many× faster the design could close than it is clocked (`period / achievable`);
    /// `None` when `achievable ≤ 0` (effectively unbounded).
    pub over_margin_ratio: Option<f64>,
    /// Hold endpoints at or below the hold-critical margin (flood risk for a hold-fixer).
    pub hold_critical: usize,
    /// True when the clock is over-margined AND a hold flood is present — the harden-risk case.
    pub warn: bool,
}

/// The shape of the hold-slack population, not just its worst point.
///
/// A hold *flood* and a handful of bad paths have the same WHS; what separates them is how
/// many endpoints sit near the cliff. A hold-fixer pads every one of those, so the
/// distribution — not the worst value — is what predicts the buffer-budget burden that
/// sank the motivating case (RSZ-0060, max buffer count reached).
#[derive(Debug, Clone, PartialEq)]
pub struct SlackDistribution {
    pub count: usize,
    pub min_ns: f64,
    pub p10_ns: f64,
    pub median_ns: f64,
    pub p90_ns: f64,
    pub max_ns: f64,
    /// Endpoints at or below the hold-critical margin — the ones a fixer will act on.
    pub critical: usize,
}

// NOT PROVIDED: the same distribution for SETUP slack.
//
// `TimingReport` carries per-endpoint hold slacks (the hold-fix ECO ranks from them) but not
// setup ones -- those live on the `Timer` and would mean widening a struct built for every
// run. The flood this advisory is about is a hold phenomenon, so the setup shape has no
// established consumer yet.
//
// Add it when something actually asks: a closure-lesson loop that wants setup shape, or a
// case where the setup distribution would have explained a failure the WNS alone did not.
// Until then it would be a wider hot struct serving nobody. See vyges-tools-internal#10.

impl SlackDistribution {
    /// `slacks` need not be sorted. `None` for an empty population: a distribution over
    /// nothing is not zero, it is absent, and reporting zeros would read as "everything is
    /// exactly on the line".
    pub fn of(slacks: &[(crate::sta::PinId, f64)]) -> Option<SlackDistribution> {
        SlackDistribution::of_in(slacks, crate::liberty::LibUnits::default())
    }

    /// [`SlackDistribution::of`] for slacks in `units` (the hold-critical margin is in ns).
    pub fn of_in(slacks: &[(crate::sta::PinId, f64)], units: crate::liberty::LibUnits) -> Option<SlackDistribution> {
        let mut v: Vec<f64> = slacks
            .iter()
            .map(|&(_, s)| s)
            .filter(|s| s.is_finite())
            .collect();
        if v.is_empty() {
            return None;
        }
        v.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        // Nearest-rank percentiles: no interpolation between endpoints, because every value
        // here is an actual endpoint's slack and inventing a value between two of them would
        // report a path that does not exist.
        let at = |q: f64| -> f64 {
            let i = ((q * (v.len() - 1) as f64).round() as usize).min(v.len() - 1);
            v[i]
        };
        Some(SlackDistribution {
            count: v.len(),
            min_ns: v[0],
            p10_ns: at(0.10),
            median_ns: at(0.50),
            p90_ns: at(0.90),
            max_ns: v[v.len() - 1],
            critical: v.iter().filter(|&&s| s * units.ns_per_unit() <= HOLD_CRIT_MARGIN_NS).count(),
        })
    }
}

impl MarginAdvisory {
    /// Derive the advisory from the target period and a completed report. Returns `None`
    /// when there is no setup timing to reason about (no endpoints, non-finite WNS, or a
    /// non-positive period).
    pub fn compute(period_ns: f64, rep: &TimingReport) -> Option<MarginAdvisory> {
        if rep.endpoints == 0 || !rep.wns.is_finite() || period_ns <= 0.0 {
            return None;
        }
        // Minimum period the worst setup path needs. WNS>0 (margin) shrinks it; WNS<0
        // (violated) grows it beyond the target — i.e. the clock is too fast.
        let achievable = period_ns - rep.wns;
        // the report's time unit in ns: the period and slacks are in the first library's unit
        let ns = rep.units.ns_per_unit();
        let (max_freq_mhz, over_margin_ratio) = if achievable * ns > 1e-3 {
            (Some(1000.0 / (achievable * ns)), Some(period_ns / achievable))
        } else {
            (None, None) // critical path ≈ 0 at this clock — finite freq not meaningful
        };
        // Over-margined when the design can close ≥ OVER_MARGIN_RATIO× faster than clocked
        // (achievable ≤ 0 satisfies this too).
        let over_margin = achievable <= period_ns / OVER_MARGIN_RATIO;
        let hold_critical = rep
            .hold_slacks
            .iter()
            .filter(|&&(_, sl)| sl * ns <= HOLD_CRIT_MARGIN_NS)
            .count();
        let hold_flood = rep.hold_endpoints > 0
            && hold_critical >= HOLD_FLOOD_MIN
            && (hold_critical as f64) >= HOLD_FLOOD_FRAC * rep.hold_endpoints as f64;
        Some(MarginAdvisory {
            achievable_ns: achievable,
            max_freq_mhz,
            target_freq_mhz: 1000.0 / (period_ns * ns),
            over_margin_ratio,
            hold_critical,
            warn: over_margin && hold_flood,
        })
    }
}

/// Render a human-readable timing report.
pub fn render_report(job: &StaJob, rep: &TimingReport) -> String {
    let mut s = String::new();
    // every time below is in the first library's unit
    let tu = rep.units.time_label();
    s.push_str(&format!("STA report — design {}\n", job.design));
    let mut cl: Vec<String> = Vec::new();
    for (n, _, p) in &job.clocks {
        let c = format!("{n}@{p:.2}{tu}");
        if !cl.contains(&c) {
            cl.push(c);
        }
    }
    if cl.len() > 1 {
        s.push_str(&format!(
            "  clocks: {}   xtalk_miller {:.2}\n",
            cl.join(", "),
            job.miller
        ));
    } else {
        s.push_str(&format!(
            "  clock {}  period {:.3} {tu}   xtalk_miller {:.2}\n",
            job.clock_port, job.period_ns, job.miller
        ));
    }
    let ocv = if job.pocv_sigma > 0.0 {
        format!(
            "POCV — per-stage sigma {:.3}, {:.1}-sigma band",
            job.pocv_sigma, job.pocv_n
        )
    } else if !job.aocv_late.is_empty() || !job.aocv_early.is_empty() {
        "AOCV — depth-dependent derate table".to_string()
    } else {
        format!(
            "flat derate — late {:.3} / early {:.3}",
            job.late_derate, job.early_derate
        )
    };
    s.push_str(&format!(
        "  OCV: {ocv}   CRPR: {}\n",
        if job.crpr { "on" } else { "off" }
    ));
    if let Some(pba) = rep.pba_wns {
        let v = if pba >= 0.0 { "MET" } else { "VIOLATED" };
        s.push_str(&format!(
            "  PBA WNS: {pba:.4} {tu}   [{v}]  (path-based re-timing)\n"
        ));
    }
    s.push_str(&format!("  endpoints: {}\n", rep.endpoints));
    if rep.endpoints == 0 {
        s.push_str("  (no timing endpoints — no primary outputs reached)\n");
        return s;
    }
    let verdict = if rep.wns >= 0.0 { "MET" } else { "VIOLATED" };
    s.push_str(&format!(
        "  WNS: {:.4} {tu}    TNS: {:.4} {tu}    [{}]\n\n",
        rep.wns, rep.tns, verdict
    ));
    s.push_str(&format!(
        "  worst path to {}  (slack {:.4} {tu}):\n",
        rep.worst_endpoint, rep.wns
    ));
    s.push_str(&format!("    {:>9}  {:>7}   node\n", "arrival", "slew"));
    for p in &rep.worst_path {
        s.push_str(&format!(
            "    {:9.4}  {:7.4}   {}\n",
            p.arrival, p.slew, p.label
        ));
    }
    if rep.hold_endpoints > 0 {
        let hverdict = if rep.whs >= 0.0 { "MET" } else { "VIOLATED" };
        s.push_str(&format!(
            "\n  hold endpoints: {}    WHS: {:.4} {tu}    THS: {:.4} {tu}    [{}]\n",
            rep.hold_endpoints, rep.whs, rep.ths, hverdict
        ));
        s.push_str(&format!(
            "  worst hold path to {}  (slack {:.4} {tu}):\n",
            rep.worst_hold_endpoint, rep.whs
        ));
        s.push_str(&format!("    {:>9}  {:>7}   node\n", "arrival", "slew"));
        for p in &rep.worst_hold_path {
            s.push_str(&format!(
                "    {:9.4}  {:7.4}   {}\n",
                p.arrival, p.slew, p.label
            ));
        }
    }
    // Timing-health advisory: achievable clock + over-margin / hold-flood warning (#10).
    if let Some(adv) = MarginAdvisory::compute(job.period_ns, rep) {
        match adv.max_freq_mhz {
            Some(f) => s.push_str(&format!(
                "\n  achievable: ~{:.3} {tu} → ~{:.1} MHz   (target {:.3} {tu} → ~{:.1} MHz)\n",
                adv.achievable_ns, f, job.period_ns, adv.target_freq_mhz
            )),
            None => s.push_str(&format!(
                "\n  achievable: critical path ≈ 0 at this clock   (target {:.3} {tu} → ~{:.1} MHz)\n",
                job.period_ns, adv.target_freq_mhz
            )),
        }
        if adv.warn {
            let ratio = adv
                .over_margin_ratio
                .map(|r| format!("~{r:.1}× faster than clocked"))
                .unwrap_or_else(|| "far faster than clocked".to_string());
            let freq = adv
                .max_freq_mhz
                .map(|f| format!("~{f:.1} MHz"))
                .unwrap_or_else(|| "a higher frequency".to_string());
            s.push_str(&format!(
                "  WARNING: over-margin — design closes {ratio} ({:.3} {tu} achievable vs {:.3} {tu} target);\n           {} of {} hold endpoints are hold-critical (≤ {:.2} ns) → expect a heavy hold-fix / buffer-budget burden.\n           Consider a faster clock ({freq} achievable) or accept the hold-fix cost.\n",
                adv.achievable_ns, job.period_ns, adv.hold_critical, rep.hold_endpoints, HOLD_CRIT_MARGIN_NS
            ));
        }
    }
    s
}

/// Render the report as machine-readable JSON (std-only, no deps).
pub fn report_json(job: &StaJob, rep: &TimingReport) -> String {
    let num = |v: f64| {
        if v.is_finite() {
            format!("{v:.6}")
        } else {
            "null".to_string()
        }
    };
    let mut s = String::new();
    s.push('{');
    s.push_str(&format!("\"design\":{:?},", job.design));
    s.push_str(&format!("\"clock\":{:?},", job.clock_port));
    // the `_ns` fields are in this unit: the first library's (ns for a ns library)
    s.push_str(&format!("\"time_unit\":{:?},", rep.units.time_name()));
    s.push_str(&format!("\"cap_unit\":{:?},", rep.units.cap_name()));
    s.push_str(&format!("\"period_ns\":{:.6},", job.period_ns));
    s.push_str(&format!("\"xtalk_miller\":{:.2},", job.miller));
    s.push_str(&format!("\"endpoints\":{},", rep.endpoints));
    s.push_str(&format!("\"wns_ns\":{},", num(rep.wns)));
    s.push_str(&format!("\"tns_ns\":{},", num(rep.tns)));
    s.push_str(&format!("\"met\":{},", rep.endpoints > 0 && rep.wns >= 0.0));
    s.push_str(&format!(
        "\"pba_wns_ns\":{},",
        rep.pba_wns.map(num).unwrap_or_else(|| "null".into())
    ));
    s.push_str(&format!("\"hold_endpoints\":{},", rep.hold_endpoints));
    s.push_str(&format!("\"whs_ns\":{},", num(rep.whs)));
    s.push_str(&format!("\"ths_ns\":{},", num(rep.ths)));
    s.push_str(&format!(
        "\"hold_met\":{},",
        rep.hold_endpoints > 0 && rep.whs >= 0.0
    ));
    // Timing-health advisory (#10). This is the half a machine consumer needs: the
    // soc-generator closure-lesson loop tunes per-PDK knob defaults from it, and it cannot
    // scrape a text report or reconstruct this from an event stream.
    //
    // `null` rather than an invented number wherever the quantity is not meaningful: no
    // setup endpoints, a non-finite WNS, or a critical path so short that a finite max
    // frequency says nothing. A consumer can tell "not applicable" from "zero".
    match MarginAdvisory::compute(job.period_ns, rep) {
        Some(adv) => {
            s.push_str("\"timing_health\":{");
            s.push_str(&format!("\"achievable_ns\":{},", num(adv.achievable_ns)));
            s.push_str(&format!(
                "\"max_freq_mhz\":{},",
                adv.max_freq_mhz.map(num).unwrap_or_else(|| "null".into())
            ));
            s.push_str(&format!(
                "\"target_freq_mhz\":{},",
                num(adv.target_freq_mhz)
            ));
            s.push_str(&format!(
                "\"over_margin_ratio\":{},",
                adv.over_margin_ratio
                    .map(num)
                    .unwrap_or_else(|| "null".into())
            ));
            s.push_str(&format!("\"hold_critical\":{},", adv.hold_critical));
            s.push_str(&format!("\"over_margin_warn\":{}", adv.warn));
            s.push('}');
            s.push(',');
        }
        None => s.push_str("\"timing_health\":null,"),
    }
    // The hold-slack shape, which is what distinguishes a flood from a few bad paths at the
    // same WHS — and therefore what predicts the hold-fix burden.
    match SlackDistribution::of_in(&rep.hold_slacks, rep.units) {
        Some(d) => {
            s.push_str("\"hold_slack_distribution\":{");
            s.push_str(&format!("\"count\":{},", d.count));
            s.push_str(&format!("\"min_ns\":{},", num(d.min_ns)));
            s.push_str(&format!("\"p10_ns\":{},", num(d.p10_ns)));
            s.push_str(&format!("\"median_ns\":{},", num(d.median_ns)));
            s.push_str(&format!("\"p90_ns\":{},", num(d.p90_ns)));
            s.push_str(&format!("\"max_ns\":{},", num(d.max_ns)));
            s.push_str(&format!("\"critical\":{}", d.critical));
            s.push('}');
            s.push(',');
        }
        None => s.push_str("\"hold_slack_distribution\":null,"),
    }
    // The single timing verdict, over both checks. `met` covers setup only, so a
    // consumer reading it alone would call a design timing-clean while it still
    // carried hold violations.
    //
    // Tri-state on purpose. `met`/`hold_met` are false both for a real violation
    // and for "that check analyzed nothing", which are very different facts. Here
    // they are kept apart: each check contributes only when it has endpoints, and
    // when neither does, the verdict is `null` — no timing evidence was produced,
    // which is not the same as failing.
    let setup_ok = rep.endpoints == 0 || rep.wns >= 0.0;
    let hold_ok = rep.hold_endpoints == 0 || rep.whs >= 0.0;
    let timing_met = if rep.endpoints == 0 && rep.hold_endpoints == 0 {
        "null".to_string()
    } else {
        (setup_ok && hold_ok).to_string()
    };
    s.push_str(&format!("\"timing_met\":{timing_met},"));
    // Timing-health advisory (#10): achievable clock + over-margin / hold-flood warning.
    if let Some(adv) = MarginAdvisory::compute(job.period_ns, rep) {
        s.push_str(&format!(
            "\"achievable_period_ns\":{:.6},",
            adv.achievable_ns
        ));
        s.push_str(&format!(
            "\"max_freq_mhz\":{},",
            adv.max_freq_mhz
                .map(|f| format!("{f:.3}"))
                .unwrap_or_else(|| "null".into())
        ));
        s.push_str(&format!("\"target_freq_mhz\":{:.3},", adv.target_freq_mhz));
        s.push_str(&format!(
            "\"over_margin_ratio\":{},",
            adv.over_margin_ratio
                .map(|r| format!("{r:.3}"))
                .unwrap_or_else(|| "null".into())
        ));
        s.push_str(&format!(
            "\"hold_critical_endpoints\":{},",
            adv.hold_critical
        ));
        s.push_str(&format!("\"over_margin_warning\":{},", adv.warn));
    }
    s.push_str(&format!(
        "\"worst_hold_endpoint\":{:?},",
        rep.worst_hold_endpoint
    ));
    s.push_str(&format!("\"worst_endpoint\":{:?},", rep.worst_endpoint));
    s.push_str("\"worst_path\":[");
    for (i, p) in rep.worst_path.iter().enumerate() {
        if i > 0 {
            s.push(',');
        }
        s.push_str(&format!(
            "{{\"label\":{:?},\"arrival_ns\":{:.6},\"slew_ns\":{:.6}}}",
            p.label, p.arrival, p.slew
        ));
    }
    s.push_str("]}\n");
    s
}

// ---- MCMM (multi-corner / multi-mode) -----------------------------------

/// One scenario's analysis within an MCMM run.
pub struct ScenarioResult {
    pub name: String,
    pub period_ns: f64,
    pub report: TimingReport,
}

/// Aggregated result of an MCMM job: every scenario, plus the worst setup and
/// worst hold across them (sign-off is the worst corner per check).
pub struct McmmReport {
    pub scenarios: Vec<ScenarioResult>,
}

impl McmmReport {
    /// Worst (minimum) setup slack across scenarios that have setup endpoints.
    pub fn worst_setup(&self) -> Option<(&str, f64)> {
        self.scenarios
            .iter()
            .filter(|s| s.report.endpoints > 0)
            .map(|s| (s.name.as_str(), s.report.wns))
            .min_by(|a, b| a.1.total_cmp(&b.1))
    }
    /// Worst (minimum) hold slack across scenarios that have hold endpoints.
    pub fn worst_hold(&self) -> Option<(&str, f64)> {
        self.scenarios
            .iter()
            .filter(|s| s.report.hold_endpoints > 0)
            .map(|s| (s.name.as_str(), s.report.whs))
            .min_by(|a, b| a.1.total_cmp(&b.1))
    }
}

/// Run every scenario `.sta` listed in the MCMM job and collect the results.
/// Each scenario is a full, independent STA (own corner libs, derates, clock).
pub fn analyze_mcmm(
    job: &StaJob,
    lib_opts: crate::liberty::LibOpts,
) -> Result<McmmReport, StaError> {
    let mut scenarios = Vec::new();
    for s in &job.scenarios {
        let sub = StaJob::load(&job.resolve(s)).map_err(|e| StaError::Parse(e.to_string()))?;
        let report = analyze_job_opts(&sub, lib_opts)?; // CLI knob propagates to every corner
                                                        // Label the row by the scenario file (the corner identity, e.g. `ss_n40C_1v60`),
                                                        // not the design name — every scenario shares the same design.
        scenarios.push(ScenarioResult {
            name: scenario_label(s),
            period_ns: sub.period_ns,
            report,
        });
    }
    if scenarios.is_empty() {
        return Err(StaError::Parse("MCMM job lists no scenarios".into()));
    }
    Ok(McmmReport { scenarios })
}

/// A scenario's display label: its file's basename without the `.sta` extension.
fn scenario_label(path: &str) -> String {
    let base = path.rsplit(['/', '\\']).next().unwrap_or(path);
    base.strip_suffix(".sta").unwrap_or(base).to_string()
}

/// Human-readable MCMM report: per-scenario slacks + the worst corner per check.
pub fn render_mcmm(job: &StaJob, rep: &McmmReport) -> String {
    let mut s = String::new();
    // the first scenario's library unit (scenarios are corners of one library set)
    let tu = rep.scenarios.first().map(|sc| sc.report.units.time_label()).unwrap_or_else(|| "ns".into());
    s.push_str(&format!("MCMM report — design {}\n", job.design));
    s.push_str(&format!("  scenarios: {}\n\n", rep.scenarios.len()));
    s.push_str(&format!(
        "  {:<20} {:>8}  {:>12}  {:>12}   verdict\n",
        "scenario", "period", "WNS setup", "WHS hold"
    ));
    for sc in &rep.scenarios {
        let r = &sc.report;
        let setup_bad = r.endpoints > 0 && r.wns < 0.0;
        let hold_bad = r.hold_endpoints > 0 && r.whs < 0.0;
        let verdict = match (setup_bad, hold_bad) {
            (false, false) => "MET",
            (true, false) => "SETUP VIOLATED",
            (false, true) => "HOLD VIOLATED",
            (true, true) => "SETUP+HOLD VIOLATED",
        };
        let wns = if r.endpoints > 0 {
            format!("{:.4}", r.wns)
        } else {
            "  —".into()
        };
        let whs = if r.hold_endpoints > 0 {
            format!("{:.4}", r.whs)
        } else {
            "  —".into()
        };
        s.push_str(&format!(
            "  {:<20} {:>8.3}  {:>12}  {:>12}   {}\n",
            sc.name, sc.period_ns, wns, whs, verdict
        ));
    }
    s.push('\n');
    match rep.worst_setup() {
        Some((name, wns)) => s.push_str(&format!(
            "  worst setup: {:.4} {tu}  (scenario {})   [{}]\n",
            wns,
            name,
            if wns >= 0.0 { "MET" } else { "VIOLATED" }
        )),
        None => s.push_str("  worst setup: (no setup endpoints)\n"),
    }
    match rep.worst_hold() {
        Some((name, whs)) => s.push_str(&format!(
            "  worst hold:  {:.4} {tu}  (scenario {})   [{}]\n",
            whs,
            name,
            if whs >= 0.0 { "MET" } else { "VIOLATED" }
        )),
        None => s.push_str("  worst hold:  (no hold endpoints)\n"),
    }
    s
}

/// MCMM report as machine-readable JSON.
pub fn mcmm_json(job: &StaJob, rep: &McmmReport) -> String {
    let num = |v: f64| {
        if v.is_finite() {
            format!("{v:.6}")
        } else {
            "null".to_string()
        }
    };
    let mut s = String::new();
    s.push('{');
    s.push_str(&format!("\"design\":{:?},", job.design));
    s.push_str("\"scenarios\":[");
    for (i, sc) in rep.scenarios.iter().enumerate() {
        if i > 0 {
            s.push(',');
        }
        let r = &sc.report;
        s.push_str(&format!(
            "{{\"name\":{:?},\"period_ns\":{:.6},\"wns_ns\":{},\"tns_ns\":{},\"whs_ns\":{},\"ths_ns\":{}}}",
            sc.name, sc.period_ns, num(r.wns), num(r.tns), num(r.whs), num(r.ths)
        ));
    }
    s.push_str("],");
    let ws = rep.worst_setup();
    let wh = rep.worst_hold();
    s.push_str(&format!(
        "\"worst_setup_ns\":{},",
        ws.map(|x| num(x.1)).unwrap_or_else(|| "null".into())
    ));
    s.push_str(&format!(
        "\"worst_setup_scenario\":{},",
        ws.map(|x| format!("{:?}", x.0))
            .unwrap_or_else(|| "null".into())
    ));
    s.push_str(&format!(
        "\"worst_hold_ns\":{},",
        wh.map(|x| num(x.1)).unwrap_or_else(|| "null".into())
    ));
    s.push_str(&format!(
        "\"worst_hold_scenario\":{},",
        wh.map(|x| format!("{:?}", x.0))
            .unwrap_or_else(|| "null".into())
    ));
    let met = ws.map(|x| x.1 >= 0.0).unwrap_or(true) && wh.map(|x| x.1 >= 0.0).unwrap_or(true);
    s.push_str(&format!("\"met\":{met}"));
    s.push_str("}\n");
    s
}

/// Convenience for callers that already hold parsed inputs (used by `demo`).
pub fn analyze_inputs(
    nl_text: &str,
    lib_text: &str,
    job: &StaJob,
) -> Result<TimingReport, StaError> {
    let nl = netlist::parse(nl_text).map_err(|e| StaError::Parse(e.to_string()))?;
    let lib = Lib::parse(lib_text).map_err(|e| StaError::Parse(e.to_string()))?;
    sta::analyze(&nl, &lib, job, None)
}

#[cfg(test)]
mod input_coverage_tests {
    use super::*;

    fn tie_fixture() -> (netlist::Netlist, Lib) {
        let d = concat!(env!("CARGO_MANIFEST_DIR"), "/examples/tie/");
        let nl = netlist::load(&format!("{d}tie.v")).unwrap();
        let lib = Lib::load(&format!("{d}tie.lib")).unwrap();
        (nl, lib)
    }

    #[test]
    fn cells_that_are_legitimately_arc_less_do_not_raise_a_warning() {
        // The calibration that decides whether this event is a signal or noise. A tie cell has
        // constant outputs and no timing BY DESIGN; so do decaps, antenna diodes and fill. On a
        // real routed block they are most of what is arc-less, and warning about them would
        // train a reader to ignore the warning — which costs more than not having it.
        let (nl, lib) = tie_fixture();
        let c = coverage::liberty(&nl, &lib);
        assert!(
            c.resolved_masters >= 4,
            "the fixture's cells resolve: {c:?}"
        );
        assert_eq!(
            c.driving_without_arcs, 0,
            "CONB is a tie cell, not a defect: {c:?}"
        );
        assert_eq!(
            c.sequential_without_constraints, 0,
            "DFRTP carries setup/hold: {c:?}"
        );
        assert!(
            !liberty_verdict(&c).0,
            "a healthy library must not ask for attention"
        );
    }

    #[test]
    fn a_sequential_cell_with_no_constraints_is_reported() {
        // The shape of a real defect: async set/reset pins carry `recovery`/`removal` and
        // nothing else, and a reader that discarded those timing types left those paths
        // unchecked while every other number looked correct.
        let (nl, mut lib) = tie_fixture();
        for c in lib.cells.values_mut() {
            if c.is_seq {
                for p in c.pins.values_mut() {
                    p.setup.clear();
                    p.hold.clear();
                    p.recovery.clear();
                    p.removal.clear();
                }
            }
        }
        let c = coverage::liberty(&nl, &lib);
        assert!(c.sequential_without_constraints > 0, "{c:?}");
        let (attention, msg) = liberty_verdict(&c);
        assert!(attention);
        assert!(msg.contains("cannot be checked"), "got: {msg}");
    }

    #[test]
    fn the_netlist_split_matches_what_the_timer_actually_skips() {
        // Physical-only is not a complaint — on a post-route design most instances are fill and
        // tap. It is reported as fact so the *timed* count is legible, and only an instance with
        // real signal pins and no Liberty cell demands attention.
        let (nl, lib) = tie_fixture();
        let c = coverage::netlist(&nl, &lib);
        assert_eq!(c.instances, nl.insts.len());
        assert_eq!(
            c.unresolved_signal, 0,
            "every fixture cell is in the fixture library"
        );
        assert!(
            !netlist_verdict(&c).0,
            "a fully resolved netlist must not warn"
        );

        // drop a cell the design uses and the same instance becomes a demand for attention
        let mut lib2 = lib;
        lib2.cells.remove("BUF");
        let c2 = coverage::netlist(&nl, &lib2);
        assert!(c2.unresolved_signal > 0, "{c2:?}");
        let (attention, msg) = netlist_verdict(&c2);
        assert!(attention);
        assert!(msg.contains("NO Liberty cell"), "got: {msg}");
    }

    #[test]
    fn an_empty_netlist_asks_for_attention_rather_than_reporting_success() {
        let c = coverage::NetlistCoverage::default();
        let (attention, msg) = netlist_verdict(&c);
        assert!(attention);
        assert!(msg.contains("zero instances"), "got: {msg}");
    }
}

#[cfg(test)]
mod spef_coverage_tests {
    use super::*;

    /// A coverage record whose names all correspond — the ordinary case, where the only
    /// question left is how much of the design the file covers.
    fn cov(design: usize, file: usize, matched: usize) -> coverage::SpefCoverage {
        coverage::SpefCoverage {
            design_nets: design,
            file_nets: file,
            matched,
            ..Default::default()
        }
    }

    /// **Names that do not correspond warn whatever the coverage percentage says.** This is the
    /// shape the netlist escaped-identifier defect took: 94.6 % coverage, and 767 nets with no
    /// parasitics because the two files spelled them differently.
    #[test]
    fn a_file_naming_nets_the_design_does_not_have_warns_however_high_coverage_is() {
        let c = coverage::SpefCoverage {
            design_nets: 14341,
            file_nets: 14238,
            matched: 13471,
            file_nets_unmatched: 767,
            coupling_refs: 177_680,
            coupling_unresolved: 4527,
        };
        assert!(c.percent() > 90.0, "the coverage number is reassuring: {:.1}%", c.percent());
        let (warn, msg) = spef_verdict(&c);
        assert!(warn, "and it still has to warn: {msg}");
        assert!(msg.contains("767"), "naming the count is the point: {msg}");
        assert!(msg.contains("4527"), "including the coupling: {msg}");
    }

    #[test]
    fn a_file_that_parsed_to_nothing_and_one_that_matched_nothing_are_told_apart() {
        // The distinction is the whole diagnostic: "we could not read it" and "we read it and
        // none of it is yours" have different causes and different fixes, and both otherwise
        // present as a run that succeeded with no parasitics applied.
        let (attn, m) = spef_verdict(&cov(100, 0, 0));
        assert!(attn);
        assert!(m.contains("zero nets"), "got: {m}");

        let (attn, m) = spef_verdict(&cov(100, 90, 0));
        assert!(attn);
        assert!(
            m.contains("matched none") && m.contains("90 net(s) in the file"),
            "got: {m}"
        );
    }

    #[test]
    fn ordinary_coverage_is_reported_without_demanding_attention() {
        let (attn, m) = spef_verdict(&cov(100, 95, 94));
        assert!(!attn, "94% coverage is not a problem to raise");
        assert!(m.contains("94 of 100") && m.contains("94.0%"), "got: {m}");
    }

    #[test]
    fn thin_coverage_still_asks_for_attention() {
        // Partial extraction is a real and quieter failure than none at all — the numbers move,
        // just not by as much as they should, so nothing looks wrong.
        let (attn, _) = spef_verdict(&cov(100, 100, 40));
        assert!(attn, "40% of the design unextracted deserves a warning");
        let (attn, _) = spef_verdict(&cov(100, 100, 60));
        assert!(!attn);
    }

    #[test]
    fn a_design_with_no_nets_does_not_divide_by_zero() {
        assert_eq!(cov(0, 0, 0).percent(), 0.0);
        let (attn, _) = spef_verdict(&cov(0, 0, 0));
        assert!(attn);
    }
}

// ---- input coverage -----------------------------------------------------------------------
// The counting lives in `vyges_loom::coverage` — shared with every other engine on the same
// data plane, so it cannot drift between them. What stays here is the **verdict**: which counts
// deserve a reader's attention in a *timing* run, and how to say so. That judgement is not
// portable — thin parasitic coverage matters to a timer and not to a netlist lint, and
// instances with no timing view are a fact on any routed design rather than a complaint.

use vyges_loom::coverage;

fn netlist_verdict(c: &coverage::NetlistCoverage) -> (bool, String) {
    if c.instances == 0 {
        return (true, "netlist parsed to zero instances".to_string());
    }
    if c.unresolved_signal > 0 {
        return (
            true,
            format!(
                "netlist: {} instance(s) of {} master(s); {} timed, {} physical-only, {} with \
                 signal pins have NO Liberty cell",
                c.instances,
                c.masters,
                c.analysable(),
                c.physical_only,
                c.unresolved_signal
            ),
        );
    }
    (
        false,
        format!(
            "netlist: {} instance(s) of {} master(s); {} timed, {} physical-only",
            c.instances,
            c.masters,
            c.analysable(),
            c.physical_only
        ),
    )
}

fn liberty_verdict(c: &coverage::LibertyCoverage) -> (bool, String) {
    let mut notes = Vec::new();
    if c.driving_without_arcs > 0 {
        notes.push(format!(
            "{} that drive an output but carry no delay arc",
            c.driving_without_arcs
        ));
    }
    if c.sequential_without_constraints > 0 {
        notes.push(format!(
            "{} sequential with no timing constraints (their paths cannot be checked)",
            c.sequential_without_constraints
        ));
    }
    let base = format!(
        "liberty: {} cell(s) loaded, {} used by the design",
        c.cells_in_lib, c.resolved_masters
    );
    if notes.is_empty() {
        (false, base)
    } else {
        (true, format!("{base} — {}", notes.join("; ")))
    }
}

fn spef_verdict(c: &coverage::SpefCoverage) -> (bool, String) {
    if c.file_nets == 0 {
        return (
            true,
            "SPEF parsed to zero nets — the file was read but yielded nothing, so this run is \
             the ideal-interconnect answer"
                .to_string(),
        );
    }
    if c.read_but_unmatched() {
        return (
            true,
            format!(
                "SPEF matched none of the design's {} net(s) ({} net(s) in the file) — names do \
                 not correspond, so this run is the ideal-interconnect answer",
                c.design_nets, c.file_nets
            ),
        );
    }
    // NAMES THAT DO NOT CORRESPOND ARE THE WARNING, not a coverage percentage.
    //
    // A design legitimately has nets a SPEF omits — an extractor skips what it treats as ideal
    // — so `matched` is always a fraction and any threshold on it is a guess. The converse is
    // not a guess: a parasitic the file went to the trouble of describing, for a net nothing in
    // the design is called, means the two files disagree about NAMES, and everything downstream
    // of that disagreement is missing without a symptom.
    //
    // This is not hypothetical and it is why the threshold below is no longer the only check.
    // On a routed sky130 block whose netlist reader kept the backslash of a Verilog escaped
    // identifier, coverage read 94.6 % — above any threshold anyone would have set — while 767
    // nets carried no parasitics and 4527 coupling references were looked up, missed, and
    // dropped, removing that crosstalk from the analysis entirely.
    if !c.names_all_correspond() {
        return (
            true,
            format!(
                "SPEF and netlist disagree about names: {} of {} net(s) in the file name \
nothing in the design, and {} of {} coupling reference(s) name no aggressor — those nets are \
timed as ideal wire and that crosstalk is absent from the analysis (SPEF still covers {} of {} \
design net(s), {:.1}%)",
                c.file_nets_unmatched,
                c.file_nets,
                c.coupling_unresolved,
                c.coupling_refs,
                c.matched,
                c.design_nets,
                c.percent()
            ),
        );
    }
    (
        c.percent() < 50.0,
        format!(
            "SPEF covers {} of {} design net(s) ({:.1}%); {} net(s) in the file, all named",
            c.matched,
            c.design_nets,
            c.percent(),
            c.file_nets
        ),
    )
}

fn emit_input_coverage(job: &StaJob, nl: &netlist::Netlist, lib: &Lib) {
    use vyges_events::{Event, Severity};
    let sev = |a: bool| if a { Severity::Warn } else { Severity::Info };
    let objs = || {
        if job.clock_port.is_empty() {
            Vec::new()
        } else {
            vec![format!("clock:{}", job.clock_port)]
        }
    };
    let (a, m) = netlist_verdict(&coverage::netlist(nl, lib));
    vyges_events::emit(
        &Event::new("vyges-sta-si", sev(a), m)
            .with_code("STA-NETLIST")
            .with_objects(objs()),
    );
    let (a, m) = liberty_verdict(&coverage::liberty(nl, lib));
    vyges_events::emit(
        &Event::new("vyges-sta-si", sev(a), m)
            .with_code("STA-LIBERTY")
            .with_objects(objs()),
    );
}

#[cfg(test)]
mod load_netlist_tests {
    use super::*;

    /// A hierarchical netlist is timed FLAT: the cells inside the top's module instances are in
    /// the netlist, under their paths, on the parent's nets. (The top alone had none of them.)
    #[test]
    fn a_hierarchical_netlist_is_flattened() {
        let dir = std::env::temp_dir().join(format!("stasi-flat-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let f = dir.join("h.v");
        std::fs::write(
            &f,
            "module sub (a, y); input a; output y; INV u (.A(a), .Y(y)); endmodule\n\
             module top (a, y); input a; output y; wire n; sub s0 (.a(a), .y(n)); sub s1 (.a(n), .y(y)); endmodule\n",
        )
        .unwrap();
        let nl = load_netlist(f.to_str().unwrap()).unwrap();
        let got: Vec<(&str, Vec<(&str, &str)>)> = nl
            .insts
            .iter()
            .map(|x| (x.name.as_str(), x.conns.iter().map(|(p, n)| (p.as_str(), n.as_str())).collect()))
            .collect();
        assert_eq!(got, [("s0/u", vec![("A", "a"), ("Y", "n")]), ("s1/u", vec![("A", "n"), ("Y", "y")])]);
        // a flat netlist is read as it always was
        std::fs::write(&f, "module top (a, y); input a; output y; INV u (.A(a), .Y(y)); endmodule\n").unwrap();
        assert_eq!(load_netlist(f.to_str().unwrap()).unwrap().insts.len(), 1);
        std::fs::remove_dir_all(&dir).ok();
    }
}

#[cfg(test)]
mod spef_add_tests {
    use super::{add_spef, Spef};

    const A: &str = "*SPEF \"IEEE 1481-1998\"\n*DESIGN \"t\"\n*DIVIDER /\n*DELIMITER :\n*T_UNIT 1 NS\n*C_UNIT 1 FF\n*R_UNIT 1 OHM\n*L_UNIT 1 HENRY\n\
*D_NET n1 3\n*CONN\n*I u1:Y O\n*I u2:A I\n*CAP\n1 n1:1 1\n2 u2:A 2\n*RES\n1 u1:Y n1:1 10\n2 n1:1 u2:A 20\n*END\n\
*D_NET n2 1\n*CONN\n*I u2:Y O\n*CAP\n1 u2:Y 1\n*END\n";
    const B: &str = "*SPEF \"IEEE 1481-1998\"\n*DESIGN \"t\"\n*DIVIDER /\n*DELIMITER :\n*T_UNIT 1 NS\n*C_UNIT 1 FF\n*R_UNIT 1 OHM\n*L_UNIT 1 HENRY\n\
*D_NET n1 4\n*CONN\n*I u1:Y O\n*I u3:A I\n*CAP\n1 n1:1 3\n2 u3:A 1\n*RES\n1 n1:1 u3:A 5\n*END\n";

    /// Rule (OpenSTA f2e10f1 / 5769fb8 / e80acc7, `SpefReader::dspfBegin`): a second read of a net
    /// ADDS to its network — the same named node gets the new caps (they sum), the new resistors
    /// join, the new pins join — and `-replace` clears it first; a net the file does not name keeps
    /// its parasitics.
    #[test]
    fn a_later_read_adds_to_a_nets_network_and_replace_clears_it_first() {
        let mut s = Spef::parse(A);
        add_spef(&mut s, Spef::parse(B), false);
        let n1 = &s.nets["n1"];
        let at = |node: &str| n1.ground.iter().filter(|(n, _)| n == node).map(|(_, c)| c).sum::<f64>();
        assert_eq!(at("n1:1"), 4.0, "1 + 3 on one node");
        assert_eq!(n1.res.len(), 3, "{:?}", n1.res);
        assert!((n1.cap_ff - 7.0).abs() < 1e-12, "{}", n1.cap_ff);
        assert_eq!(n1.pins.len(), 3, "u1:Y once, u2:A, u3:A: {:?}", n1.pins);
        assert!(s.nets.contains_key("n2"), "untouched");

        let mut s = Spef::parse(A);
        add_spef(&mut s, Spef::parse(B), true);
        assert_eq!(s.nets["n1"].res.len(), 1, "replaced");
        assert!((s.nets["n1"].cap_ff - 4.0).abs() < 1e-12);
        assert!(s.nets.contains_key("n2"), "a net the file does not name is kept");
    }
}
