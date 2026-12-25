// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `profile` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_base::profile::*;

#[cfg(feature = "profile")]
pub use enabled::*;

pub use crate::profile_count;
pub use crate::profile_scope;

#[cfg(feature = "profile")]
pub mod enabled {
pub use ::solidcore_base::profile::enabled::*;

    use core::sync::atomic::{AtomicU64, Ordering};
    use std::io::{self, Write};
    use std::sync::{Arc, Mutex, MutexGuard, PoisonError};

    #[cfg(test)]
    pub mod tests {

        // (by path, since the macros are in another crate once the kernel is cut)
        use crate::Kernel;
        use crate::{profile_count, profile_scope};

        fn inner(k: &mut Kernel, fail: bool) -> Result<(), &'static str> {
            profile_scope!(k, "inner");
            profile_count!(k, Evaluations, 3);
            if fail {
                return Err("an early return closes the scope");
            }
            k.memoize_curve_caches = !k.memoize_curve_caches;
            Ok(())
        }

        fn outer(k: &mut Kernel) {
            profile_scope!(k, "outer");
            let _ = inner(k, false);
            let _ = inner(k, true);
            profile_count!(k, Evaluations, 1);
        }

        #[test]
        fn scopes_aggregate_by_path_and_close_on_early_returns() {
            let mut k = Kernel::default();
            outer(&mut k);
            outer(&mut k);
            {
                profile_scope!(k, "inner");
            }
            let p = k.take_profile();
            let names: Vec<_> = p
                .scopes
                .iter()
                .map(|s| (s.name, s.parent, s.depth, s.calls))
                .collect();
            assert_eq!(
                names,
                [
                    ("outer", None, 0, 2),
                    ("inner", Some(0), 1, 4),
                    ("inner", None, 0, 1)
                ]
            );
            assert_eq!(p.scopes[0].counters[0], 14);
            assert_eq!(p.scopes[1].counters[0], 12);
            let outer = p.summary.iter().find(|e| e.name == "outer").unwrap();
            assert_eq!(outer.self_counters[0], 2);
            let inner = p.summary.iter().find(|e| e.name == "inner").unwrap();
            assert_eq!(inner.count, 5);
            assert!(k.take_profile().scopes.is_empty());
        }

        #[test]
        fn self_time_excludes_children_and_recursion_counts_once() {
            fn recurse(k: &mut Kernel, n: u32) {
                profile_scope!(k, "recurse");
                if n > 0 {
                    recurse(k, n - 1);
                }
            }
            let mut k = Kernel::default();
            recurse(&mut k, 3);
            let p = k.take_profile();
            assert_eq!(p.scopes.len(), 4);
            let e = &p.summary[0];
            assert_eq!((e.name, e.count), ("recurse", 4));
            #[cfg(not(target_arch = "wasm32"))]
            {
                assert_eq!(e.total_ns, p.scopes[0].dur_ns);
                let self_sum: u64 = p.scopes.iter().map(|s| s.self_ns.unwrap()).sum();
                assert_eq!(e.self_ns, Some(self_sum));
                assert!(self_sum <= p.scopes[0].dur_ns.unwrap());
            }
        }

        #[test]
        fn jsonl_lines_are_json_objects() {
            let mut k = Kernel::default();
            outer(&mut k);
            let mut out = Vec::new();
            k.take_profile().write_jsonl(&mut out).unwrap();
            let text = String::from_utf8(out).unwrap();
            let lines: Vec<_> = text.lines().collect();
            assert_eq!(lines.len(), 4);
            for line in lines {
                let v: serde_json::Value = serde_json::from_str(line).unwrap();
                assert!(v["name"].is_string());
            }
            assert!(text.contains("\"counters\":{\"evaluations\":7}"));
        }
    }
}
