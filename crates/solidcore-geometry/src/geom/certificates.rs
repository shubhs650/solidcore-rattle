// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::certificates` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geom::geom::certificates::*;
use crate::methods::*;

use std::collections::HashMap;
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};

use crate::error::Result;
use crate::geom::content::{Content, ContentId, Digest};
use crate::Kernel;

/// Methods of [`Rigor`] that need more than its own crate has.
pub trait RigorInGeometry: Sized {
    #[must_use]
    fn of(k: &Kernel) -> Self;
}

impl RigorInGeometry for Rigor {
    /// The rigor `k` works at: [`Rigor::Stated`] with "Certify geometry" off, else
    /// [`Rigor::Proved`].
    #[must_use]
    fn of(k: &Kernel) -> Self {
        if k.uncertified() {
            Self::Stated
        } else {
            Self::Proved
        }
    }
}

/// The store `k` reads and keeps, locked. A panic elsewhere while it was held left only whole
/// entries in it (each insert is one), so it is read on.
pub fn lock(k: &Kernel) -> MutexGuard<'_, Certificates> {
    k.certificates
        .lock()
        .unwrap_or_else(PoisonError::into_inner)
}

/// The key of `proof` on what `write` writes into the digest, with the kernel's tolerances and
/// fixes when `kernel_inputs` (a proof that reads none of them, a pure function of its numbers,
/// passes `false` and so meets its answer on any kernel). `None` when the kernel keeps no memo
/// ([`Kernel::memoize_curve_caches`] off) or `write` finds content with no digest.
pub fn key(
    k: &Kernel,
    proof: Proof,
    kernel_inputs: bool,
    write: impl FnOnce(&mut Digest) -> Option<()>,
) -> Option<ContentId> {
    key_digest(k, proof, kernel_inputs, write).map(|d| d.finish())
}

/// [`key`]'s digest before it is finished, for a proof with several answers over the same
/// content (each part of it): the caller writes what tells the parts apart and finishes each,
/// so the content is digested once.
pub(crate) fn key_digest(
    k: &Kernel,
    proof: Proof,
    kernel_inputs: bool,
    write: impl FnOnce(&mut Digest) -> Option<()>,
) -> Option<Digest> {
    if !k.memoize_curve_caches {
        return None;
    }
    let mut d = Digest::new();
    d.tag(0xCE27);
    d.u64(proof as u64);
    if kernel_inputs {
        let _ = std::fmt::write(&mut d, format_args!("{:?}", k.tolerances));
        for (name, on) in k.fixes.flags() {
            d.bool(on);
            let _ = std::fmt::write(&mut d, format_args!("{name}"));
        }
    }
    write(&mut d)?;
    Some(d)
}

/// The key of `proof` on the debug text of `record` (which writes every double so that it reads
/// back exactly), with the kernel's tolerances and fixes ([`key`]).
pub(crate) fn key_of_record(
    k: &Kernel,
    proof: Proof,
    record: &dyn std::fmt::Debug,
) -> Option<ContentId> {
    key(k, proof, true, |d| {
        let _ = std::fmt::write(d, format_args!("\n{record:?}"));
        Some(())
    })
}

/// The key of `proof` on the contents `parts` (each [`Content`]; `None` when one has no digest)
/// and the numbers `numbers`, read by no kernel input ([`key`]).
pub fn key_of_content(
    k: &Kernel,
    proof: Proof,
    parts: &[&dyn Content],
    numbers: &[f64],
) -> Option<ContentId> {
    key(k, proof, false, |d| {
        for part in parts {
            part.content(d)?;
        }
        d.f64s(numbers);
        Some(())
    })
}

/// The answer `prove` gives under `key`: kept from an earlier proof at `rigor` or higher, else
/// proved now and kept at `rigor`. `rigor` is what `prove` reaches: [`Rigor::of`] the kernel for
/// a proof that takes stated values with "Certify geometry" off, [`Rigor::Proved`] for one that
/// proves whatever the setting (a pure function of its numbers), so that what a fast run proved
/// serves the certified run after it. A `None` key (no memo, or content with no digest) proves
/// every time. Only an answer that finished is kept, never an error.
///
/// # Errors
///
/// Those of `prove`.
pub fn proved_once(
    k: &Kernel,
    key: Option<ContentId>,
    rigor: Rigor,
    prove: impl FnOnce() -> Result<f64>,
) -> Result<f64> {
    let Some(key) = key else {
        return prove();
    };
    if let Some(hit) = lock(k).get(key, rigor) {
        return Ok(hit);
    }
    let value = prove()?;
    let mut store = lock(k);
    store.proofs += 1;
    store.keep(key, Certificate { value, rigor });
    Ok(value)
}

/// Keeps `value` under `key` as proved now, counted with the proofs ([`Certificates::counts`]):
/// for a proof that may find no answer, which [`proved_once`] cannot keep.
pub(crate) fn keep_proved(k: &Kernel, key: ContentId, value: f64) {
    let mut store = lock(k);
    store.proofs += 1;
    store.keep(
        key,
        Certificate {
            value,
            rigor: Rigor::Proved,
        },
    );
}

/// Keeps `value` under `key` as reached by `k` (its rigor), for an answer a stage reached
/// another way than a later stage asks for it (a writer that knows the bound a reader would
/// prove).
pub fn keep(k: &Kernel, key: Option<ContentId>, value: f64) {
    if let Some(key) = key {
        lock(k).keep(
            key,
            Certificate {
                value,
                rigor: Rigor::of(k),
            },
        );
    }
}
