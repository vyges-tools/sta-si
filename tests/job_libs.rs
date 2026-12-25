//! A job names its libraries on one `lib:` line, comma-separated, or on a line each.
use vyges_sta_si::job::StaJob;

fn libs(lines: &str) -> Vec<String> {
    let text = format!("design: t\nnetlist: t.v\nclock: clk 1.0\n{lines}");
    StaJob::parse(&text, ".").unwrap().libs
}

/// Only the last line was read before: the cells of the others went without timing, silently.
#[test]
fn repeated_lib_lines_add_up() {
    let one = libs("lib: a.lib, b.lib, c.lib\n");
    assert_eq!(one.len(), 3);
    assert_eq!(libs("lib: a.lib\nlib: b.lib, c.lib\n"), one);
}
