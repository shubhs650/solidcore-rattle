// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `cancel` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_ops1::cancel::*;
#[allow(unused_imports)]
use ::solidcore::methods::*;


use std::cell::RefCell;
use std::sync::{Arc, Weak};

pub use solidcore::kernel::CancelToken;

#[cfg(test)]
pub mod tests {

    use super::*;

    #[test]
    fn scopes_nest_and_end() {
        assert!(current().is_none() && !is_cancelled());
        let (outer, inner) = (CancelToken::new(), CancelToken::new());
        within(&outer, || {
            assert!(!is_cancelled());
            within(&inner, || {
                outer.cancel();
                assert!(is_cancelled(), "the inner scope stops with the outer token");
                outer.reset();
                inner.cancel();
                assert!(is_cancelled());
            });
            assert!(
                !is_cancelled(),
                "the inner token does not stop the outer scope"
            );
        });
        assert!(current().is_none());
    }

    #[test]
    fn mesh_reduction_uses_the_current_token() {
        let token = CancelToken::new();
        token.cancel();
        within(&token, || {
            assert!(matches!(
                crate::reduce_mesh(&[], &[], None, 0),
                Err(crate::Error::Cancelled)
            ));
        });
        assert!(crate::reduce_mesh(&[], &[], None, 0).is_ok());
    }

    #[test]
    fn a_panic_ends_the_scope() {
        let token = CancelToken::new();
        let r = ::caught::catch_unwind(|| within(&token, || panic!("inside")));
        assert!(r.is_err());
        assert!(current().is_none());
    }
}
