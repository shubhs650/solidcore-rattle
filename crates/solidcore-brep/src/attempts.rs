// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `attempts` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_base::attempts::*;


#[cfg(feature = "attempts")]
pub mod enabled {

    use core::fmt::Write as _;
    use std::cell::RefCell;
    use std::sync::{Mutex, PoisonError};

    #[derive(Debug)]
    pub(super) struct Open {
        id: u64,
        parent: Option<u64>,
        depth: usize,
        path: &'static str,
        #[cfg(not(target_arch = "wasm32"))]
        start: std::time::Instant,
        pub(super) notes: Vec<(&'static str, String)>,
    }

    struct Record {
        id: u64,
        parent: Option<u64>,
        depth: usize,
        path: &'static str,
        ms: Option<f64>,
        outcome: &'static str,
        reason: Option<String>,
        notes: Vec<(&'static str, String)>,
    }

    struct Log {
        next: u64,
        records: Vec<Record>,
    }

    static LOG: Mutex<Log> = Mutex::new(Log {
        next: 0,
        records: Vec::new(),
    });

    thread_local! {
        static STACK: RefCell<Vec<u64>> = const { RefCell::new(Vec::new()) };
    }

    pub(super) fn open(path: &'static str) -> Open {
        let id = {
            let mut log = LOG.lock().unwrap_or_else(PoisonError::into_inner);
            log.next += 1;
            log.next
        };
        let (parent, depth) = STACK.with(|s| {
            let mut s = s.borrow_mut();
            let p = s.last().copied();
            let d = s.len();
            s.push(id);
            (p, d)
        });
        Open {
            id,
            parent,
            depth,
            path,
            #[cfg(not(target_arch = "wasm32"))]
            start: std::time::Instant::now(),
            notes: Vec::new(),
        }
    }

    pub(super) fn close(o: Open, outcome: &'static str, reason: Option<String>) {
        #[cfg(not(target_arch = "wasm32"))]
        let ms = Some(o.start.elapsed().as_secs_f64() * 1000.0);
        #[cfg(target_arch = "wasm32")]
        let ms = None;
        STACK.with(|s| {
            let mut s = s.borrow_mut();
            if let Some(at) = s.iter().rposition(|&i| i == o.id) {
                s.truncate(at);
            }
        });
        let reason = reason.map(|r| {
            let mut r = r.replace('\n', " ");
            if r.len() > 400 {
                let mut cut = 400;
                while !r.is_char_boundary(cut) {
                    cut -= 1;
                }
                r.truncate(cut);
            }
            r
        });
        let mut log = LOG.lock().unwrap_or_else(PoisonError::into_inner);
        log.records.push(Record {
            id: o.id,
            parent: o.parent,
            depth: o.depth,
            path: o.path,
            ms,
            outcome,
            reason,
            notes: o.notes,
        });
    }

    fn quote(out: &mut String, s: &str) {
        out.push('"');
        for c in s.chars() {
            match c {
                '"' => out.push_str("\\\""),
                '\\' => out.push_str("\\\\"),
                c if (c as u32) < 0x20 => {
                    let _ = write!(out, "\\u{:04x}", c as u32);
                }
                c => out.push(c),
            }
        }
        out.push('"');
    }

    pub(super) fn take_jsonl() -> String {
        let records = {
            let mut log = LOG.lock().unwrap_or_else(PoisonError::into_inner);
            core::mem::take(&mut log.records)
        };
        let mut out = String::new();
        for r in records {
            let _ = write!(out, "{{\"id\":{},\"parent\":", r.id);
            match r.parent {
                Some(p) => {
                    let _ = write!(out, "{p}");
                }
                None => out.push_str("null"),
            }
            let _ = write!(out, ",\"depth\":{},\"path\":", r.depth);
            quote(&mut out, r.path);
            if let Some(ms) = r.ms {
                let _ = write!(out, ",\"ms\":{ms:.3}");
            }
            out.push_str(",\"outcome\":");
            quote(&mut out, r.outcome);
            if let Some(reason) = &r.reason {
                out.push_str(",\"reason\":");
                quote(&mut out, reason);
            }
            if !r.notes.is_empty() {
                out.push_str(",\"notes\":{");
                for (i, (k, v)) in r.notes.iter().enumerate() {
                    if i > 0 {
                        out.push(',');
                    }
                    quote(&mut out, k);
                    out.push(':');
                    quote(&mut out, v);
                }
                out.push('}');
            }
            out.push_str("}\n");
        }
        out
    }
}

#[cfg(all(feature = "test-support", feature = "attempts"))]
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
