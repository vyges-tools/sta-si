//! Incremental timing — the optimizer fast path behind [`crate::sta::Timer::update`].
//!
//! After a cell swap (resize / Vt-swap), only a small **forward cone** of the timing
//! graph can change: the resized cell's own arcs, and the load its input pins present to
//! their drivers. This module persists the built graph and recomputes **only that cone**,
//! reusing the cached arrival/slew for everything outside it — `O(cone)` instead of `O(N)`.
//!
//! It is deliberately narrow. The capture is built (and the fast path is eligible) only for
//! the **simple** timing context: no SPEF (ideal interconnect, so net delays are zero and
//! there is no signal-integrity coupling that would make a local recompute unsound), flat
//! OCV derate (no AOCV/POCV bands), and no path-based pass. Within that context the per-move
//! checks below must also hold, or [`IncGraph::try_update`] returns `None` and the caller
//! does a full re-analysis:
//!   - the new cell is combinational and has the same connected footprint as the old one,
//!   - the changed cone does not reach a clock pin (a clock-network edit is not localizable),
//!   - no setup/hold endpoint in the cone changes which flop launches it (a launch-flop change
//!     would move clock-side constants this fast path caches).
//!
//! Structure: an immutable [`IncTopo`] (adjacency, arc tables, topo order, endpoint records —
//! never mutated, so it is shared and never cloned) and a cheap-to-clone [`IncState`] (the
//! per-node arrival/slew/load arrays + a small override map for swapped cell arcs). The
//! optimizer's `checkpoint`/`restore` snapshot only the state, so speculation stays cheap.
//!
//! The arithmetic here mirrors the simple-context branches of `sta::build_report`'s `relax`
//! (no Ceff shielding since there is no SPEF; net delay 0; flat derate; no sigma band). A
//! shadow-check test (`tests/timer.rs`) asserts the incremental result is byte-identical to a
//! full re-analysis after random moves, so the two code paths can never silently diverge.

use std::collections::HashMap;

use crate::liberty::{Arc, Constraint, Dir, Lib};
use crate::netlist::Netlist;
use crate::sta::{PathNode, Timing, TimingReport};

/// A reverse-adjacency timing edge into a node (simple context: net delay is zero).
#[derive(Clone)]
pub(crate) enum InEdge {
    /// driver → sink interconnect; rise→rise / fall→fall, zero delay, slew passes through.
    Net { from: usize },
    /// a cell arc (related input pin → this output pin), delay from the NLDM tables.
    Cell { from: usize, arc: Box<Arc> },
}

/// Per-lane (0 = rise, 1 = fall) propagation state retained so a cone recompute can seed
/// itself from cached upstream values and reproduce the full-graph result exactly.
#[derive(Clone)]
pub(crate) struct Lanes {
    pub arr: Vec<[f64; 2]>,
    pub slew: Vec<[f64; 2]>,
    pub from: Vec<[Pred; 2]>,
}

/// A lane's predecessor: `(node, that node's lane)`. An inverting or non-unate arc feeds an
/// output edge from the OTHER input edge, so the node alone cannot be followed edge by edge.
pub(crate) type Pred = Option<(usize, usize)>;

/// The path into `v` on edge `l` (0 = rise, 1 = fall), followed lane by lane: every node at
/// the edge the path actually carries there — what the reference reports for one path end.
///
/// Up to the register clock pin an ideal clock launches it from, the path is at the clock's own
/// time and transition (`ideal`): the network's own delay is no part of it.
#[allow(clippy::too_many_arguments)]
pub(crate) fn lane_path(labels: &crate::labels::Labels, arr: &[[f64; 2]], slew: &[[f64; 2]], from: &[[Pred; 2]], ideal: &IdealClks, late: bool, v: usize, l: usize) -> Vec<PathNode> {
    let mut chain = vec![(v, l)];
    let (mut v, mut l) = (v, l);
    while let Some((u, ul)) = from[v][l] {
        chain.push((u, ul));
        (v, l) = (u, ul);
    }
    chain.reverse();
    let launch = chain.iter().enumerate().find_map(|(at, &(i, k))| ideal.get(&i).filter(|c| c.launches).map(|c| (at, c.arr[usize::from(late)][k], c.slew)));
    chain
        .into_iter()
        .enumerate()
        .map(|(at, (i, k))| {
            let (arrival, slew) = match launch {
                Some((to, a, s)) if at <= to => (a, s[k]),
                _ => (arr[i][k], slew[i][k]),
            };
            PathNode { label: labels[i].to_string(), arrival, slew }
        })
        .collect()
}

/// What an ideal clock brings to a clock pin, in place of its network's own arrival and slew.
#[derive(Clone)]
pub(crate) struct IdealClk {
    /// the clock's transition, rise and fall
    pub slew: [f64; 2],
    /// its arrival, `[early, late][rise, fall]`
    pub arr: [[f64; 2]; 2],
    /// a register's pin, not one that only passes the clock on (an integrated clock gate's)
    pub launches: bool,
}

/// Every clock pin an ideal clock reaches, by node.
pub(crate) type IdealClks = HashMap<usize, IdealClk>;

/// A setup capture endpoint whose required time depends on the data slew at the pin
/// (`required = base − setup_constraint(ck_slew, data_slew)`); the clock-side `base`
/// (capture-clock arrival + edge relation + CRPR − uncertainty) is cached.
pub(crate) struct SetupRec {
    pub idx: usize,
    pub base: f64,
    pub cons: Vec<Constraint>,
    pub ck_slew: f64,
    pub launch_ck: Option<usize>,
}

/// A hold endpoint: `slack = arr_min + base − hold_constraint(ck_slew, data_slew_min)`,
/// with the clock-side `base` (CRPR − capture-clock arrival − edge relation − uncertainty)
/// cached.
pub(crate) struct HoldRec {
    pub idx: usize,
    pub base: f64,
    pub cons: Vec<Constraint>,
    pub ck_slew: f64,
    pub launch_ck: Option<usize>,
    /// an output port's check: no library constraint, `base` is the whole requirement
    pub port: bool,
}

/// Whether swapping `old` for `new` leaves the **clock network** untouched.
///
/// On a propagated clock this timer builds the clock tree, finds the least common
/// ancestor of a launch/capture pair, and credits CRPR from the OCV spread there. So changing a
/// flop's CK-pin capacitance changes clock arrival at *every other flop on that net* and shifts
/// the CRPR credit of every pair whose common point lies below the change — emphatically not a
/// cone-local edit.
///
/// When the CK pin's capacitance is **identical**, none of that happens: the clock driver sees
/// the same load, so every clock arrival, slew and CRPR credit is unchanged by construction, and
/// only the data-side effects remain (the CK→Q arc, the D-pin load, and the setup/hold
/// constraint tables). That is the shape of a **Vt swap** — same size, same load, different
/// threshold — which is the standard flop-level hold fix.
///
/// Deliberately strict: every clock pin must exist in both cells with the same capacitance. An
/// unknown is a refusal, not an assumption.
fn ck_load_preserving(old: &crate::liberty::Cell, new: &crate::liberty::Cell) -> bool {
    // both must agree on which pin is the clock, or we are not comparing like with like
    if old.clock_pin != new.clock_pin {
        return false;
    }
    for (name, op) in &old.pins {
        if !op.clock {
            continue;
        }
        let Some(np) = new.pins.get(name) else {
            return false; // clock pin missing from the replacement
        };
        if !np.clock || crate::sta::pin_load_caps(np).map(|e| e.map(f64::to_bits)) != crate::sta::pin_load_caps(op).map(|e| e.map(f64::to_bits)) {
            return false; // any change in clock load perturbs the clock network
        }
    }
    // and the replacement must not introduce a clock pin the original did not have
    new.pins.iter().all(|(name, np)| !np.clock || old.pins.get(name).is_some_and(|op| op.clock))
}

/// Immutable timing topology — built once, never mutated, never cloned.
pub(crate) struct IncTopo {
    pub n: usize,
    pub labels: crate::labels::Labels,
    pub label2idx: crate::labels::LabelIndex,
    pub succ: Vec<Vec<usize>>,      // forward adjacency (cone discovery)
    pub in_edges: Vec<Vec<InEdge>>, // reverse adjacency (node recompute)
    pub topo_pos: Vec<usize>,       // rank of each node in a valid topo order
    pub is_ck: Vec<bool>,
    pub ideal_ck: IdealClks,
    pub is_endpoint: Vec<bool>,
    pub excluded_setup: Vec<bool>,
    pub net_driver: HashMap<String, usize>, // net name → driver node
    pub setup_recs: Vec<SetupRec>,
    pub hold_recs: Vec<HoldRec>,
    pub late_derate: f64,
    pub early_derate: f64,
    pub input_slew: f64,
}

/// Mutable propagated state — cloned on `checkpoint`, restored on `restore`.
#[derive(Clone)]
pub(crate) struct IncState {
    /// Driver load per output edge (lane 0 rise, 1 fall) — see `sta::pin_load_caps`.
    pub node_load: Vec<[[f64; 2]; 2]>,
    pub late: Lanes,
    pub early: Lanes,
    // collapsed (worst-lane) state, kept in sync with the lanes.
    pub arrival: Vec<f64>,
    pub slew: Vec<f64>,
    pub from: Vec<Option<usize>>,
    pub arr_min: Vec<f64>,
    pub slew_min: Vec<f64>,
    pub from_min: Vec<Option<usize>>,
    pub endpoint_req: Vec<f64>, // output ports (constant) + flop D (recomputed via setup_recs)
    /// Clock-source-launched arrivals (see `sta::Timing::clk_arrival`). Invariant here: an
    /// edit anywhere on a clock-launched path bails to the full pass below, so this is
    /// carried forward rather than recomputed.
    pub clk_arrival: Vec<f64>,
    /// swapped-in cell arcs for resized output nodes (overrides `IncTopo::in_edges`).
    pub overrides: HashMap<usize, Vec<InEdge>>,
}

/// The persistent graph an [`crate::sta::Timer`] keeps for incremental updates.
pub(crate) struct IncGraph {
    pub topo: IncTopo,
    pub state: IncState,
}

/// worst (max) constraint over a pin's groups, interpolated at the operating slews —
/// ⛔ PER DATA EDGE, and it must stay identical to the full builder's. A check exists for
/// one edge at a time, so each edge's arrival is scored against that edge's constraint;
/// pairing an extremum arrival with the worse constraint scores a check that does not
/// exist. If this and `sta.rs` ever disagree, a cell swap re-scores the design differently
/// from a full analysis and nothing says so.
fn eval_cons_edge(cons: &[Constraint], rising: bool, clk_slew: f64, data_slew: f64) -> f64 {
    cons.iter()
        .filter(|c| checks_edge(c, rising))
        .map(|c| c.eval_edge(rising, clk_slew, data_slew))
        .fold(f64::NEG_INFINITY, f64::max)
}

/// Whether a check constrains this DATA edge: only an edge whose table the library gives
/// (`rise_constraint` for rising data). The reference builds one check arc per edge that has a
/// model and none for the other (`LibertyBuilder::makeFromTransitionArcs`): sky130's reset pins
/// state `recovery_rising` with a `rise_constraint` alone — the release — so a falling reset
/// carries no recovery check. Read as a zero constraint instead, it was one.
pub(crate) fn checks_edge(c: &Constraint, rising: bool) -> bool {
    !if rising { &c.rise } else { &c.fall }.values.is_empty()
}

/// identical to `build_report`'s `eval_cons`.
#[allow(dead_code)]
fn eval_cons(cons: &[Constraint], clk_slew: f64, data_slew: f64) -> f64 {
    cons.iter()
        .map(|c| c.eval(clk_slew, data_slew))
        .fold(f64::NEG_INFINITY, f64::max)
}

/// Collapse a node's lanes to the worst lane index (max for late, min for early).
fn pick(lanes: &Lanes, v: usize, late: bool) -> usize {
    let a = lanes.arr[v];
    if late {
        if a[0] >= a[1] {
            0
        } else {
            1
        }
    } else if a[0] <= a[1] {
        0
    } else {
        1
    }
}

impl IncGraph {
    /// The current in-edges of a node: the swapped-in override if resized, else the base.
    fn in_edges(&self, v: usize) -> &[InEdge] {
        self.state
            .overrides
            .get(&v)
            .map(Vec::as_slice)
            .unwrap_or(&self.topo.in_edges[v])
    }

    /// Recompute one node's per-lane arrival/slew/from from its in-edges, given the current
    /// working lanes (predecessors already settled in topo order). `late` selects the
    /// max-delay (setup) vs min-delay (hold) lane choice. Mirrors `relax`'s simple branches.
    fn recompute_node(&self, v: usize, lanes: &mut Lanes, late: bool) {
        let init = if late {
            f64::NEG_INFINITY
        } else {
            f64::INFINITY
        };
        let derate = if late {
            self.topo.late_derate
        } else {
            self.topo.early_derate
        };
        let load_lanes = self.state.node_load[v][late as usize];
        let mut arr = [init; 2];
        let mut slew = [self.topo.input_slew; 2];
        let mut from = [None; 2];
        for e in self.in_edges(v) {
            match e {
                InEdge::Net { from: u } => {
                    for l in 0..2 {
                        let a = lanes.arr[*u][l];
                        if !a.is_finite() {
                            continue;
                        }
                        let better = if late { a > arr[l] } else { a < arr[l] };
                        if better {
                            arr[l] = a; // zero net delay
                            slew[l] = lanes.slew[*u][l]; // sink slew passes through
                            from[l] = Some((*u, l));
                        }
                    }
                }
                InEdge::Cell { from: u, arc } => {
                    for ol in 0..2 {
                        // a one-edge arc (`combinational_rise` / `_fall`) drives only that output edge;
                        // the other has no table, and read anyway it timed as ZERO delay
                        if !arc.out_edges.drives(ol == 0) {
                            continue;
                        }
                        // the early pass reads an arc's retaining tables (see `sta::timing`)
                        let (dt, st, _) = arc.gate_tables(ol == 0, late);
                        for il in 0..2 {
                            let feeds = arc.feeds(il == 0, ol == 0); // the reference's edge pairs (latch D->Q, tri-state by kind)
                            if !feeds {
                                continue;
                            }
                            if !lanes.arr[*u][il].is_finite() {
                                continue;
                            }
                            // a launch on an ideal clock: the clock's time and transition
                            let (a_in, sin) = match arc.clk_edge.and_then(|_| self.topo.ideal_ck.get(u)) {
                                Some(c) => (c.arr[usize::from(late)][il], c.slew[il]),
                                None => (lanes.arr[*u][il], lanes.slew[*u][il]),
                            };
                            let leff = load_lanes[ol]; // no SPEF → no resistive shielding
                            let (d, sout) = if !arc.ccs.is_empty() && !arc.retained(ol == 0, late) {
                                arc.ccs
                                    .delay_slew(ol == 0, sin, leff, 0.3, 0.7)
                                    .unwrap_or((dt.lookup(sin, leff), st.lookup(sin, leff)))
                            } else {
                                (dt.lookup(sin, leff), st.lookup(sin, leff))
                            };
                            let metric = a_in + d * derate; // flat derate, no sigma band
                            let better = if late {
                                metric > arr[ol]
                            } else {
                                metric < arr[ol]
                            };
                            if better {
                                arr[ol] = metric;
                                slew[ol] = sout;
                                from[ol] = Some((*u, il));
                            }
                        }
                    }
                }
            }
        }
        lanes.arr[v] = arr;
        lanes.slew[v] = slew;
        lanes.from[v] = from;
    }

    /// first clock pin reached walking the data path backward (launch flop's CK).
    fn launch_ck(&self, endpoint: usize, pred: &[Option<usize>]) -> Option<usize> {
        let mut v = endpoint;
        while let Some(u) = pred[v] {
            if self.topo.is_ck[u] {
                return Some(u);
            }
            v = u;
        }
        None
    }

    /// Try the fast path for a batch of cell swaps `(inst, old_cell, new_cell)`. Returns the
    /// refreshed report + query snapshot, or `None` to signal the caller to do a full
    /// re-analysis (the move is not safely localizable). On `None` the state may be partly
    /// mutated — the caller discards this `IncGraph` and rebuilds, so that is harmless.
    pub(crate) fn try_update(
        &mut self,
        nl: &Netlist,
        lib: &Lib,
        moves: &[(String, String, String)],
    ) -> Option<(TimingReport, Timing)> {
        let mut seeds: Vec<usize> = Vec::new();
        // Tier A (see docs/loom/incremental-timing-sequential-cells.md): a sequential swap that
        // leaves CK load untouched changes the endpoint's setup/hold CONSTRAINT TABLES, which
        // live in the immutable topology. Collect replacements here and apply them where the
        // records are evaluated — the same override trick the arc rebuild already uses.
        let mut cons_override: HashMap<usize, (Vec<Constraint>, Vec<Constraint>)> = HashMap::new();

        for (inst, old_c, new_c) in moves {
            let new_cell = lib.cell(new_c)?;
            let old_cell = lib.cell(old_c)?;
            // Sequential cells are handled only under an EXPLICIT positive condition — see
            // `ck_load_preserving`. The rule for this path is that anything it does not fully
            // understand is a miss, never a guess, so the condition is proved rather than the
            // old bail relaxed.
            if (new_cell.is_seq || new_cell.clock_pin.is_some())
                && !ck_load_preserving(old_cell, new_cell)
            {
                return None;
            }
            // A `when` condition the old cell does not state was never looked at: the constants of
            // this instance may decide it, which only the full pass works out.
            if !crate::sim::conditions(new_cell).is_subset(&crate::sim::conditions(old_cell)) {
                return None;
            }
            let iref = nl.insts.iter().find(|i| &i.name == inst)?;
            for (pin, net) in &iref.conns {
                // footprint must match: same pin, same direction in both cells.
                let nd = new_cell.pins.get(pin).map(|p| p.direction)?;
                let od = old_cell.pins.get(pin).map(|p| p.direction)?;
                if nd != od {
                    return None;
                }
                match nd {
                    Dir::In if new_cell.pins[pin].clock => {
                        // A clock input under Tier A: its capacitance is identical (that is the
                        // precondition), so the clock net's driver sees no change and must NOT
                        // seed the cone — seeding here would walk into the clock network and
                        // trip the clock-in-cone bail on an edit that provably cannot perturb it.
                        debug_assert_eq!(
                            crate::sta::pin_load_caps(&new_cell.pins[pin]).map(|e| e.map(f64::to_bits)),
                            crate::sta::pin_load_caps(&old_cell.pins[pin]).map(|e| e.map(f64::to_bits))
                        );
                    }
                    Dir::In => {
                        // a data endpoint's setup/hold tables belong to the CELL, so a swap
                        // changes the check itself, not just the arrival
                        if new_cell.is_seq {
                            if let Some(ep) = self.topo.label2idx.get(&self.topo.labels, &format!("{inst}/{pin}")) {
                                cons_override.insert(
                                    ep,
                                    (
                                        new_cell.pins[pin].setup.clone(),
                                        new_cell.pins[pin].hold.clone(),
                                    ),
                                );
                            }
                        }
                        // input pin cap changed → the net's driver sees a different load.
                        let d = *self.topo.net_driver.get(net)?;
                        let old_cap = crate::sta::pin_load_caps(&old_cell.pins[pin]);
                        let new_cap = crate::sta::pin_load_caps(&new_cell.pins[pin]);
                        for mm in 0..2 {
                            for l in 0..2 {
                                self.state.node_load[d][mm][l] += new_cap[mm][l] - old_cap[mm][l];
                            }
                        }
                        seeds.push(d);
                    }
                    Dir::Out => {
                        // output pin: rebuild its incoming cell arcs from the new cell, held
                        // as an override so the base topology stays immutable.
                        let ox = self.topo.label2idx.get(&self.topo.labels, &format!("{inst}/{pin}"))?;
                        let conn: HashMap<&str, &str> = iref
                            .conns
                            .iter()
                            .map(|(p, n)| (p.as_str(), n.as_str()))
                            .collect();
                        let mut edges: Vec<InEdge> = Vec::new();
                        for arc in &new_cell.pins[pin].arcs {
                            if !conn.contains_key(arc.related_pin.as_str()) {
                                continue;
                            }
                            let from = self
                                .topo
                                .label2idx
                                .get(&self.topo.labels, &format!("{inst}/{}", arc.related_pin))?;
                            edges.push(InEdge::Cell {
                                from,
                                arc: Box::new(arc.clone()),
                            });
                        }
                        self.state.overrides.insert(ox, edges);
                        seeds.push(ox);
                    }
                    _ => {}
                }
            }
        }

        // forward cone = nodes reachable from the seeds. A clock pin in the cone means the
        // edit touches the clock network — not localizable here.
        let n = self.topo.n;
        let mut in_cone = vec![false; n];
        let mut stack = seeds;
        let mut cone: Vec<usize> = Vec::new();
        while let Some(u) = stack.pop() {
            if in_cone[u] {
                continue;
            }
            in_cone[u] = true;
            if self.topo.is_ck[u] {
                return None; // clock-network edit
            }
            // A node on a clock-source-launched path (e.g. the branch that forwards the
            // clock to an output port) would need that pass rerun, which this fast path
            // does not do. Ordinary data nodes are unaffected: a flop's Q is not on one.
            if self
                .state
                .clk_arrival
                .get(u)
                .copied()
                .unwrap_or(f64::NEG_INFINITY)
                .is_finite()
            {
                return None;
            }
            cone.push(u);
            for &w in &self.topo.succ[u] {
                if !in_cone[w] {
                    stack.push(w);
                }
            }
        }
        cone.sort_by_key(|&v| self.topo.topo_pos[v]);

        // recompute late + early lanes over the cone, in topo order (sources outside the
        // cone keep their cached lanes; sources inside it have no in-edges → unchanged).
        let mut late = self.state.late.clone();
        let mut early = self.state.early.clone();
        for &v in &cone {
            if self.in_edges(v).is_empty() {
                continue;
            }
            self.recompute_node(v, &mut late, true);
            self.recompute_node(v, &mut early, false);
        }
        // collapse the cone nodes into working collapsed arrays.
        let mut arrival = self.state.arrival.clone();
        let mut slew = self.state.slew.clone();
        let mut from = self.state.from.clone();
        let mut arr_min = self.state.arr_min.clone();
        let mut slew_min = self.state.slew_min.clone();
        let mut from_min = self.state.from_min.clone();
        for &v in &cone {
            let l = pick(&late, v, true);
            arrival[v] = late.arr[v][l];
            slew[v] = late.slew[v][l];
            from[v] = late.from[v][l].map(|p| p.0);
            let m = pick(&early, v, false);
            arr_min[v] = early.arr[v][m];
            slew_min[v] = early.slew[v][m];
            from_min[v] = early.from[v][m].map(|p| p.0);
        }

        // recompute the slew-dependent endpoint required times for cone-touched setup
        // endpoints, bailing if any changed launch flop (cached clock-side terms).
        let mut endpoint_req = self.state.endpoint_req.clone();
        for r in &self.topo.setup_recs {
            if !in_cone[r.idx] {
                continue;
            }
            if self.launch_ck(r.idx, &from) != r.launch_ck {
                return None;
            }
            let cons = cons_override.get(&r.idx).map(|(su, _)| su).unwrap_or(&r.cons);
            // per edge, then folded back into the single `endpoint_req` this path carries,
            // so `endpoint_req - arrival` still yields the per-edge slack downstream.
            let mut best = f64::INFINITY;
            for l in 0..2 {
                let a = late.arr[r.idx][l];
                if !a.is_finite() {
                    continue;
                }
                let sv = eval_cons_edge(cons, l == 0, r.ck_slew, late.slew[r.idx][l]);
                best = best.min(r.base - sv - a);
            }
            endpoint_req[r.idx] = if best.is_finite() {
                best + arrival[r.idx]
            } else {
                r.base - eval_cons_edge(cons, true, r.ck_slew, slew[r.idx])
            };
        }
        for r in &self.topo.hold_recs {
            if in_cone[r.idx] && self.launch_ck(r.idx, &from_min) != r.launch_ck {
                return None;
            }
        }

        // ---- assemble the report (same reductions as build_report) ----
        let mut wns = f64::INFINITY;
        let mut tns = 0.0;
        let mut worst = None;
        let mut worst_slack = f64::INFINITY;
        let mut endpoints = 0;
        for v in 0..n {
            // `is_endpoint` is sized to the current topology; the cached state arrays can
            // be shorter after a rebuild added nodes (an inserted delay cell is never an
            // endpoint), so this test must stay first and the reads below stay guarded.
            if !self.topo.is_endpoint[v] || self.topo.excluded_setup[v] {
                continue;
            }
            // same two launch models as the full pass: delay from the launch edge, and
            // an absolute time carried from a clock source's own edge.
            let clk_a = self
                .state
                .clk_arrival
                .get(v)
                .copied()
                .unwrap_or(f64::NEG_INFINITY);
            let arr_v = arrival[v].max(clk_a);
            if !arr_v.is_finite() {
                continue;
            }
            endpoints += 1;
            let slack = endpoint_req[v] - arr_v;
            if slack < 0.0 {
                tns += slack;
            }
            wns = wns.min(slack);
            // the reference's report order on a tie (`crate::sta::reported_before`)
            if worst.is_none_or(|w| crate::sta::reported_before(&self.topo.labels, lib.units.time_s, slack, v, worst_slack, w)) {
                worst_slack = slack;
                worst = Some(v);
            }
        }
        // A per-edge setup check reports the path of the edge that set its slack (as the full
        // pass does); an output port or a clock-launched arrival keeps the collapsed path.
        let worst_edge = worst.and_then(|v| {
            let clk_a = self.state.clk_arrival.get(v).copied().unwrap_or(f64::NEG_INFINITY);
            if clk_a > arrival[v] {
                return None;
            }
            let r = self.topo.setup_recs.iter().find(|r| r.idx == v)?;
            let cons = cons_override.get(&v).map(|(su, _)| su).unwrap_or(&r.cons);
            (0..2)
                .filter(|&l| late.arr[v][l].is_finite())
                .map(|l| (l, r.base - eval_cons_edge(cons, l == 0, r.ck_slew, late.slew[v][l]) - late.arr[v][l]))
                .fold(None, |b: Option<(usize, f64)>, (l, s)| if b.is_none_or(|(_, bs)| s < bs) { Some((l, s)) } else { b })
                .map(|(l, _)| (v, l))
        });
        let (worst_endpoint, worst_path) = match worst_edge {
            Some((v, l)) => (self.topo.labels[v].to_string(), lane_path(&self.topo.labels, &late.arr, &late.slew, &late.from, &self.topo.ideal_ck, true, v, l)),
            None => self.trace(worst, &arrival, &slew, &from),
        };

        let mut whs = f64::INFINITY;
        let mut ths = 0.0;
        let mut worst_hold = None;
        let mut worst_hold_slack = f64::INFINITY;
        let mut hold_endpoints = 0;
        let mut hold_slacks: Vec<(usize, f64)> = Vec::new();
        for r in &self.topo.hold_recs {
            if arr_min[r.idx] == f64::INFINITY {
                continue;
            }
            hold_endpoints += 1;
            let cons = cons_override.get(&r.idx).map(|(_, ho)| ho).unwrap_or(&r.cons);
            let mut slack = f64::INFINITY;
            let mut slack_lane = 0;
            for l in 0..2 {
                let a = early.arr[r.idx][l];
                if !a.is_finite() {
                    continue;
                }
                let hv = if r.port { 0.0 } else { eval_cons_edge(cons, l == 0, r.ck_slew, early.slew[r.idx][l]) };
                if a + r.base - hv < slack {
                    slack = a + r.base - hv;
                    slack_lane = l;
                }
            }
            if !slack.is_finite() {
                hold_endpoints -= 1;
                continue;
            }
            hold_slacks.push((r.idx, slack));
            if slack < 0.0 {
                ths += slack;
            }
            whs = whs.min(slack);
            if worst_hold.is_none_or(|(w, _)| crate::sta::reported_before(&self.topo.labels, lib.units.time_s, slack, r.idx, worst_hold_slack, w)) {
                worst_hold_slack = slack;
                worst_hold = Some((r.idx, slack_lane));
            }
        }
        let (worst_hold_endpoint, worst_hold_path) = match worst_hold {
            Some((v, l)) => (self.topo.labels[v].to_string(), lane_path(&self.topo.labels, &early.arr, &early.slew, &early.from, &self.topo.ideal_ck, false, v, l)),
            None => (String::new(), Vec::new()),
        };

        let report = TimingReport {
            wns: if endpoints == 0 { f64::INFINITY } else { wns },
            tns,
            endpoints,
            worst_endpoint,
            worst_path,
            whs: if hold_endpoints == 0 {
                f64::INFINITY
            } else {
                whs
            },
            ths,
            hold_endpoints,
            worst_hold_endpoint,
            worst_hold_path,
            hold_slacks,
            pba_wns: None, // pba disqualifies the fast path at build time
            units: lib.units,
            check_paths: Vec::new(),
            latch_borrow: Vec::new(),
        };
        let timing = Timing::new(
            self.topo.labels.clone(),
            self.topo.is_endpoint.clone(),
            self.topo.excluded_setup.clone(),
            arrival.clone(),
            self.state.clk_arrival.clone(),
            slew.clone(),
            arr_min.clone(),
            slew_min.clone(),
            self.state.node_load.iter().map(|l| l[1][0].max(l[1][1])).collect::<Vec<f64>>(),
            endpoint_req.clone(),
            late.slew.clone(),
            self.state.node_load.iter().map(|l| l[1]).collect::<Vec<[f64; 2]>>(),
            self.topo.ideal_ck.clone(),
        );

        // commit the recomputed state.
        self.state.late = late;
        self.state.early = early;
        self.state.arrival = arrival;
        self.state.slew = slew;
        self.state.from = from;
        self.state.arr_min = arr_min;
        self.state.slew_min = slew_min;
        self.state.from_min = from_min;
        self.state.endpoint_req = endpoint_req;
        Some((report, timing))
    }

    /// trace a worst-slack path from `end` back to its source via the `pred` pointers.
    fn trace(
        &self,
        end: Option<usize>,
        arrival: &[f64],
        slew: &[f64],
        pred: &[Option<usize>],
    ) -> (String, Vec<PathNode>) {
        match end {
            Some(mut v) => {
                let end_label = self.topo.labels[v].to_string();
                let mut chain = vec![v];
                while let Some(u) = pred[v] {
                    chain.push(u);
                    v = u;
                }
                chain.reverse();
                // up to an ideal clock's launch, the clock's own values (as `lane_path`), the later
                // and slower edge's as everything here is collapsed
                let launch = chain.iter().enumerate().find_map(|(at, i)| {
                    let c = self.topo.ideal_ck.get(i).filter(|c| c.launches)?;
                    Some((at, c.arr[1][0].max(c.arr[1][1]), c.slew[0].max(c.slew[1])))
                });
                let path = chain
                    .into_iter()
                    .enumerate()
                    .map(|(at, i)| {
                        let (arrival, slew) = match launch {
                            Some((to, a, s)) if at <= to => (a, s),
                            _ => (arrival[i], slew[i]),
                        };
                        PathNode { label: self.topo.labels[i].to_string(), arrival, slew }
                    })
                    .collect();
                (end_label, path)
            }
            None => (String::new(), Vec::new()),
        }
    }
}
