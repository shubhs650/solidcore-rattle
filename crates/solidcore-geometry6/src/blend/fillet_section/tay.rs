// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_section::tay` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::blend::fillet_section::tay::*;
pub(crate) use ::solidcore_geometry2::blend::fillet_section::tay::*;

use crate::math::det;
use core::ops::{Add, Div, Mul, Sub};
use std::collections::BTreeMap;
use std::sync::{Arc, Mutex, MutexGuard, OnceLock, PoisonError};

use super::interval::Ivl;
use super::series::{GnScalar, VSer};
use crate::kernel::Kernel;
use crate::surface::procedural_blend::count_area_sum;

/// `sm_GnAreaCells`: enclosures of I's Taylor coefficients in w over intervals of w, on a
/// grid of cells over an edge's thumbweights, each computed once: cell k's series holds
/// `I^(m)(w) / m!` for every w in it, and the hull of the cells an interval meets holds
/// them over that interval. An interval off the grid is taken on its own, and I at a
/// point of w (the root's guess) too: each once, kept by its ends' bits (the same w, the
/// same sum; f9b133a, smlib#109), an interval's ends first widened to a grid matched to
/// its width ([`snap_out`], #13383).
#[derive(Clone, Debug, Default)]
pub struct GnAreaCells {
    /// `lOrder`: n.
    pub order: usize,
    /// `sE`: the cells' ends.
    pub ends: Vec<f64>,
    /// `sHave`, `sI`, `sOff`, `sAt`: the enclosures, one store shared by this one's copies
    /// (not upstream: the section build's spans certified beside each other read and add to
    /// one store, [`super::section`]'s `SpanAhead`). Each is worked out once, by the first
    /// copy that asks for it, from its cell, its interval or its point alone, so which copy
    /// that was changes no bit of it; a copy asking while another works it out waits for it.
    pub memo: Arc<Mutex<AreaMemo>>,
}

impl PartialEq for GnAreaCells {
    /// The same grid and the same enclosures worked out (one store, or two that hold the
    /// same).
    fn eq(&self, other: &Self) -> bool {
        if self.order != other.order || self.ends != other.ends {
            return false;
        }
        if Arc::ptr_eq(&self.memo, &other.memo) {
            return true;
        }
        let mine = self.memo().values();
        mine == other.memo().values()
    }
}

impl GnAreaCells {
    /// The store, also after a panic on another thread that held it (its lock is only held
    /// to take out or add a slot).
    fn memo(&self) -> MutexGuard<'_, AreaMemo> {
        self.memo.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// `Init`: `cells` cells over `[lo, hi]`, with a store of its own (copies taken before
    /// keep the one they share).
    pub fn init(&mut self, n: usize, lo: f64, hi: f64, cells: u16) {
        self.order = n;
        self.ends.clear();
        for k in 0..=cells {
            self.ends
                .push(lo + (hi - lo) * f64::from(k) / f64::from(cells));
        }
        self.memo = Arc::new(Mutex::new(AreaMemo {
            series: (0..cells).map(|_| Slot::default()).collect(),
            ..AreaMemo::default()
        }));
    }

    /// Takes in the enclosures `other`, cells on the same grid, worked out and this one has
    /// not (nothing where they share this one's store). Each is worked out from its cell,
    /// its interval or its point alone, so either one's is the other's: what this one holds
    /// afterwards only saves work. Another grid's are left out. Not upstream.
    pub fn absorb(&mut self, other: &GnAreaCells) {
        if Arc::ptr_eq(&self.memo, &other.memo)
            || self.order != other.order
            || self.ends != other.ends
        {
            return;
        }
        let (series, off, at) = other.memo().values();
        let mut mine = self.memo();
        for (slot, theirs) in mine.series.iter().zip(series) {
            if let Some(v) = theirs {
                let _ = slot.set(v);
            }
        }
        for (key, v) in off {
            let _ = mine.off.entry(key).or_default().set(v);
        }
        for (key, v) in at {
            let _ = mine.at.entry(key).or_default().set(v);
        }
    }

    /// How many cells, intervals off the grid and points have their enclosures worked out.
    #[cfg(feature = "test-support")]
    pub fn kept(&self) -> (usize, usize, usize) {
        let (series, off, at) = self.memo().values();
        (series.iter().flatten().count(), off.len(), at.len())
    }

    /// `At`: I at `w`, an enclosure.
    pub fn at(&mut self, k: &Kernel, w: f64) -> Ivl {
        let order = self.order;
        let slot = Arc::clone(self.memo().at.entry(w.to_bits()).or_default());
        *slot.get_or_init(|| {
            count_area_sum(k);
            gn_area_sum::<Ivl>(order, Ivl::from(w))
        })
    }

    /// `Over`'s interval off the grid, taken on its own once, and the interval it is summed
    /// over: `w` widened by [`snap_out`], or `w` itself where the widened interval would
    /// reach w = 1 and `w` does not (I's integrand divides by `1 - w + w t` and `1 - w t`,
    /// which vanish there; the sum over `w` stays finite).
    fn off_grid(&mut self, k: &Kernel, w: Ivl) -> (Tay<Ivl>, Ivl) {
        let order = self.order;
        let wide = snap_out(w);
        let w = if wide.hi >= 1.0 && w.hi < 1.0 {
            w
        } else {
            wide
        };
        let key = (w.lo.to_bits(), w.hi.to_bits());
        let slot = Arc::clone(self.memo().off.entry(key).or_default());
        let series = *slot.get_or_init(|| {
            count_area_sum(k);
            gn_area_sum_shared(order, Tay::of_terms(w, Ivl::from(1.0)))
        });
        (series, w)
    }

    /// `Over`: the series of I in w over the interval `w`.
    pub fn over(&mut self, k: &Kernel, w: Ivl) -> Tay<Ivl> {
        self.over_held(k, w).0
    }

    /// [`Self::over`], and an interval that holds `w` over all of which the series holds
    /// I's coefficients: off the grid the interval it was summed over (#13383), on the
    /// grid `w` itself (the cells' hull holds more; the fork's Newton test takes `w`).
    pub fn over_held(&mut self, k: &Kernel, w: Ivl) -> (Tay<Ivl>, Ivl) {
        let cells = self.ends.len().saturating_sub(1);
        let (Some(&front), Some(&back)) = (self.ends.first(), self.ends.last()) else {
            return self.off_grid(k, w);
        };
        if cells < 1 || !(w.lo >= front && w.hi <= back) {
            return self.off_grid(k, w);
        }
        // std::upper_bound / std::lower_bound, less one, clamped to the cells
        let ub = self.ends.partition_point(|&e| e <= w.lo);
        let lb = self.ends.partition_point(|&e| e < w.hi);
        let top = cells - 1;
        let k0 = ub.saturating_sub(1).min(top);
        let k1 = lb.saturating_sub(1).min(top).max(k0);
        let mut r = Tay::<Ivl>::zero();
        for k in k0..=k1 {
            let (Some(&e0), Some(&e1)) = (self.ends.get(k), self.ends.get(k + 1)) else {
                continue;
            };
            let order = self.order;
            let Some(slot) = self.memo().series.get(k).map(Arc::clone) else {
                continue;
            };
            let sk = *slot.get_or_init(|| {
                gn_area_sum_shared(order, Tay::of_terms(Ivl::new(e0, e1), Ivl::from(1.0)))
            });
            for (rm, &sm) in r.c.iter_mut().zip(&sk.c) {
                *rm = if k == k0 { sm } else { rm.hull(sm) };
            }
        }
        (r, w)
    }
}
