// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::hash_table` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geom::geom::hash_table::*;

use crate::error::{Result, SolidError};
use crate::geom::extent3d::Extent3d;
use crate::geom::tol::xsect_tol3d;
use crate::kernel::Kernel;
use crate::math::det;
use crate::math::{Point3, UNDEF_DOUBLE};

/// Methods of [`ObjsInVoxels`] that need more than its own crate has.
pub trait ObjsInVoxelsInGeometry7<T: Copy + PartialEq>: Sized {
    fn find_coincident_pairs(
        &mut self,
        k: &Kernel,
        opts: FindPairsOptions<'_>,
    ) -> Result<CoincidentPairs>;
}

impl<T: Copy + PartialEq> ObjsInVoxelsInGeometry7<T> for ObjsInVoxels<T> {
    /// Pairs of point items sharing a voxel whose distance is below the
    /// intersection tolerance `SmXSectTol3d(tolA + tolB)` (compared squared),
    /// each pair of items listed once (`FindCoincidentPairs`).
    ///
    /// Every pair of items within a bucket is compared, except, with
    /// `opts.limit_index`, a pair whose two items are both below it. The histogram,
    /// when given, accumulates every gap compared.
    ///
    /// # Errors
    ///
    /// [`SolidError::InvalidInput`] when `opts.buckets` names a bucket index past the
    /// table (undefined behaviour upstream).
    fn find_coincident_pairs(
        &mut self,
        k: &Kernel,
        opts: FindPairsOptions<'_>,
    ) -> Result<CoincidentPairs> {
        let FindPairsOptions {
            limit_index,
            buckets,
            mut histogram,
        } = opts;
        let mut out = CoincidentPairs::default();
        let mut heads: Vec<Option<usize>> = Vec::new();
        if let Some(list) = buckets {
            for &b in list {
                let Some(&h) = self.hash.buckets.get(b) else {
                    return Err(SolidError::InvalidInput {
                        operation: "geom::hash_table::ObjsInVoxels::find_coincident_pairs",
                        reason: "bucket index out of range",
                    });
                };
                heads.push(h);
            }
        } else {
            let mut cur = self.hash.used_buckets;
            while let Some(c) = cur {
                heads.push(Some(c));
                cur = self
                    .hash
                    .bucket_items
                    .get(c)
                    .and_then(|r| r.next_used_bucket);
            }
        }
        for head in heads {
            let mut beg = head.and_then(|h| self.hash.bucket_items.get(h).copied());
            while let Some(b) = beg {
                beg = b
                    .next_bucket_item
                    .and_then(|n| self.hash.bucket_items.get(n).copied());
                // this beg entry's point item
                let Some(beg_pi) = b.item else {
                    continue;
                };
                let mut end = b
                    .next_bucket_item
                    .and_then(|n| self.hash.bucket_items.get(n).copied());
                while let Some(e) = end {
                    end = e
                        .next_bucket_item
                        .and_then(|n| self.hash.bucket_items.get(n).copied());
                    // when asked - skip pairs with both point items below the limit index
                    // (presumably checked for coincidence on a previous call)
                    if limit_index.is_some_and(|lim| b.item_id < lim && e.item_id < lim) {
                        continue;
                    }
                    let Some(end_pi) = e.item else {
                        continue;
                    };
                    let (Some(end_item), Some(beg_item)) = (
                        self.point_items.get(end_pi).copied(),
                        self.point_items.get(beg_pi).copied(),
                    ) else {
                        continue;
                    };
                    let xs = xsect_tol3d(k, beg_item.zone_tol + end_item.zone_tol);
                    let xs_sq = xsect_tol3d(k, xs * xs);
                    let gap_sq = (beg_item.point - end_item.point).length_squared();
                    if let Some(h) = histogram.as_deref_mut() {
                        if let Some(c) = h.get_mut(gap_histogram_index(gap_sq.sqrt())) {
                            *c = c.wrapping_add(1);
                        }
                    }
                    if gap_sq < xs_sq {
                        let mut known = false;
                        for (&c1, &c2) in out.first.iter().zip(&out.second) {
                            let (Some(i1), Some(i2)) = (
                                self.point_items.get(c1).map(|p| p.item),
                                self.point_items.get(c2).map(|p| p.item),
                            ) else {
                                continue;
                            };
                            if i1 != beg_item.item && i1 != end_item.item {
                                continue;
                            }
                            if (i1 == beg_item.item && i2 == end_item.item)
                                || (i2 == beg_item.item && i1 == end_item.item)
                            {
                                known = true;
                                break;
                            }
                        }
                        if !known {
                            out.first.push(beg_pi);
                            out.second.push(end_pi);
                        }
                    }
                }
            }
        }
        Ok(out)
    }
}
