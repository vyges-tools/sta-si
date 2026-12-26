//! `set_max_delay` / `set_min_delay` against the reference timer: 17 constraint sets on one small
//! design with two unrelated clocks (one ideal, one through its network), every end point's setup
//! and hold slack. `tests/golden/path_delay/reference.tsv` holds the reference's numbers;
//! `scripts/correlate-path-delay.sh` makes them again.
use std::collections::BTreeMap;
use std::process::Command;

const GOLD: &str = "tests/golden/path_delay";

/// `[max, min]` slack of the end as the probe prints it.
fn slacks(text: &str) -> [Option<f64>; 2] {
    let (mut out, mut at) = ([None; 2], None);
    for l in text.lines().filter_map(|l| l.strip_prefix("probe|")).map(str::trim) {
        match l {
            "Path Type: max" => at = Some(0),
            "Path Type: min" => at = Some(1),
            _ if l.contains(" slack (") => {
                if let Some(k) = at.take() {
                    out[k] = l.split_whitespace().next().and_then(|v| v.parse().ok());
                }
            }
            _ => {}
        }
    }
    out
}

fn run(dir: &std::path::Path, case: &str, sdc: &str, end: &str) -> String {
    std::fs::write(dir.join(format!("{case}.sdc")), sdc).unwrap();
    let tcl = format!("read_liberty ex.lib\nread_verilog ex.v\nlink_design ex\nread_sdc {case}.sdc\nreport_checks -path_delay min_max -digits 4\n");
    std::fs::write(dir.join(format!("{case}.tcl")), tcl).unwrap();
    let out = Command::new(env!("CARGO_BIN_EXE_vyges-sta-si"))
        .args(["tcl", &format!("{case}.tcl")])
        .current_dir(dir)
        .env("VYGES_DEBUG", "sta-si:vy_probe_end=1")
        .env("VYGES_STA_PROBE_END", end)
        .output()
        .unwrap();
    String::from_utf8_lossy(&out.stderr).to_string()
}

fn dir(name: &str) -> std::path::PathBuf {
    let dir = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
    std::fs::create_dir_all(&dir).unwrap();
    for f in ["ex.lib", "ex.v"] {
        std::fs::copy(format!("{GOLD}/{f}"), dir.join(f)).unwrap();
    }
    dir
}

#[test]
fn every_end_has_the_reference_slack() {
    let dir = dir("path_delay");
    let base = std::fs::read_to_string(format!("{GOLD}/base.sdc")).unwrap();
    let text = std::fs::read_to_string(format!("{GOLD}/cases.txt")).unwrap();
    let cases: BTreeMap<&str, &str> = text.split("== ").skip(1).map(|c| c.split_once('\n').unwrap()).collect();
    let mut compared = 0;
    let mut wrong = Vec::new();
    for row in std::fs::read_to_string(format!("{GOLD}/reference.tsv")).unwrap().lines().filter(|l| !l.starts_with('#')) {
        let f: Vec<&str> = row.split('\t').collect();
        let ours = slacks(&run(&dir, f[0], &format!("{base}{}", cases[f[0]]), f[1]));
        for (k, what) in ["max", "min"].iter().enumerate() {
            let want: Option<f64> = f[2 + k].parse().ok();
            compared += 1;
            let same = match (want, ours[k]) {
                (Some(a), Some(b)) => (a - b).abs() < 1.1e-4,
                (a, b) => a.is_none() && b.is_none(),
            };
            if !same {
                wrong.push(format!("{} {} {what}: {want:?} there, {:?} here", f[0], f[1], ours[k]));
            }
        }
    }
    assert_eq!(compared, 170);
    assert!(wrong.is_empty(), "{wrong:#?}");
}

/// A delay on a pin inside the logic cuts the path in the reference; here it reaches nothing, and
/// the run says so.
#[test]
fn a_delay_inside_the_logic_is_said() {
    let dir = dir("path_delay_inside");
    let base = std::fs::read_to_string(format!("{GOLD}/base.sdc")).unwrap();
    let text = run(&dir, "inside", &format!("{base}set_max_delay 0.1 -to [get_pins g1/A]\n"), "r2/D");
    assert!(text.contains("path delay: g1 is neither a register nor a port; not applied there"), "{text}");
    let text = run(&dir, "outside", &format!("{base}set_max_delay 0.9 -to [get_pins r2/D]\n"), "r2/D");
    assert!(!text.contains("STA-PATH-DELAY"), "{text}");
}
