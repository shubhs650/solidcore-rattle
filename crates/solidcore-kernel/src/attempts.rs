// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `attempts` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_base::attempts::*;


#[cfg(all(test, feature = "attempts"))]
pub mod tests {

    use super::*;

    #[test]
    fn nested_tries_record_their_parent_and_outcome() {
        let _ = take_jsonl();
        let outer = begin("t.outer");
        let mut inner = begin("t.inner");
        inner.note("k", &3);
        inner.failed(&"no room");
        outer.built();
        let log = take_jsonl();
        let lines: Vec<&str> = log.lines().collect();
        assert_eq!(lines.len(), 2, "{log}");
        assert!(
            lines[0].contains("\"path\":\"t.inner\"") && lines[0].contains("\"depth\":1"),
            "{log}"
        );
        assert!(
            lines[0].contains("\"outcome\":\"failed\"") && lines[0].contains("\\\"no room\\\""),
            "{log}"
        );
        assert!(lines[0].contains("\"notes\":{\"k\":\"3\"}"), "{log}");
        assert!(
            lines[1].contains("\"path\":\"t.outer\"") && lines[1].contains("\"parent\":null"),
            "{log}"
        );
    }
}
