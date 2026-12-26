// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::curve_class::p8` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_geometry3::intersect::curve_class::p8::*;
pub(crate) use ::solidcore_geometry4::intersect::curve_class::p8::*;

use super::p1::EVAL_1ST;
use crate::curve::crv_on_surf::CrvOnSurf;
use crate::curve::curve::p8::CurveIntersectOptions;
use crate::curve::curve::{Curve, CurveKind};
use crate::curve::line::Line;
use crate::error::intersect::IntersectFailure;
use crate::error::{ignore_status, ignored, Result, SolidError};
use crate::geom::extent1d::Extent1d;
use crate::geom::extent2d::Extent2d;
use crate::geom::global_solver::SolverOperation;
use crate::geom::solution_array::{ObjectKind, SolutionObject};
use crate::geom::solution_array::{Solution, SolutionType};
use crate::geom::tol::{
    are_parallel, are_perpendicular, eff_zero_param, xsect_tol_3d_from_zones, zone_tol_3d,
    SmallTopoType,
};
use crate::intersect::curve_class::{
    ClassificationInit, CurveClassification, FoundInterval, IntervalPosition, NO_INTERVAL,
};
use crate::intersect::point_class::{ClassGeometry, ClassObject, ClassObjectKind, PointClassType};
use crate::kernel::Kernel;
use crate::math::{Point2, Point3, Vec2, Vec3, BIG_DOUBLE, EFF_ZERO};
use crate::nurbs::b_spline_surface::SurfParamType;
use crate::nurbs::b_spline_surface_n_lib::p2::OrientType;
use crate::nurbs::knots::Side;
use crate::surface::plane::Plane;
use crate::surface::surface::p5::DropPointOptions;
use crate::surface::surface::{Surface, SurfaceKind};
use crate::surface::volume::{Discontinuities3d, Volume};

/// The caller's geometry plus the temporary boundaries of one p8 call: native keeps
/// every temporary alive (and resolvable through the end objects that insertion
/// records) until the member returns.
pub struct WithTemporaries<'a, G, O> {
    inner: &'a G,
    curves: Vec<(O, &'a Curve)>,
    surfaces: Vec<(O, &'a Surface)>,
}

impl<'a, G: ClassGeometry<O>, O: ClassObject + 'static> WithTemporaries<'a, G, O> {
    pub fn curves(inner: &'a G, curves: &'a [Curve]) -> Self {
        Self {
            inner,
            curves: curves
                .iter()
                .enumerate()
                .filter_map(|(i, c)| O::temporary(i, ClassObjectKind::Curve).map(|h| (h, c)))
                .collect(),
            surfaces: Vec::new(),
        }
    }
    pub fn surfaces(inner: &'a G, surfaces: &'a [Surface]) -> Self {
        Self {
            inner,
            curves: Vec::new(),
            surfaces: surfaces
                .iter()
                .enumerate()
                .filter_map(|(i, s)| O::temporary(i, ClassObjectKind::Surface).map(|h| (h, s)))
                .collect(),
        }
    }
}

impl<G: ClassGeometry<O>, O: ClassObject + 'static> ClassGeometry<O> for WithTemporaries<'_, G, O> {
    fn curve(&self, o: O) -> Option<&Curve> {
        match self.curves.iter().find(|(h, _)| *h == o) {
            Some((_, c)) => Some(*c),
            None => self.inner.curve(o),
        }
    }
    fn intersect_curve(&self, o: O) -> Option<&Curve> {
        if self.curves.iter().any(|(h, _)| *h == o) {
            return None;
        }
        self.inner.intersect_curve(o)
    }
    fn surface(&self, o: O) -> Option<&Surface> {
        match self.surfaces.iter().find(|(h, _)| *h == o) {
            Some((_, s)) => Some(*s),
            None => self.inner.surface(o),
        }
    }
    fn volume(&self, o: O) -> Option<&Volume> {
        self.inner.volume(o)
    }
    fn point(&self, o: O) -> Option<Point3> {
        self.inner.point(o)
    }
    fn classification_vertex_point(&self, vertex: O) -> Option<Point3> {
        self.inner.classification_vertex_point(vertex)
    }
    fn topology_zone_tol_3d(&self, object: O) -> Option<f64> {
        self.inner.topology_zone_tol_3d(object)
    }
    fn vertex_face_gap(&self, vertex: O, surface: &Surface, face: Option<O>) -> Option<f64> {
        self.inner.vertex_face_gap(vertex, surface, face)
    }
    fn owner_of(
        &self,
        owner: crate::geom::object::ObjectRef,
    ) -> Option<crate::geom::object::ObjectRef> {
        self.inner.owner_of(owner)
    }
}

impl<O: ClassObject + 'static> CurveClassification<O> {

    pub fn neighbors(
        &self,
        index: usize,
        position: IntervalPosition,
    ) -> (Option<usize>, Option<usize>) {
        if position == IntervalPosition::Start {
            (Some(index), index.checked_sub(1))
        } else {
            (
                index.checked_add(1).filter(|i| *i < self.size()),
                Some(index),
            )
        }
    }
    pub fn mid_class(&self, index: Option<usize>) -> Result<PointClassType> {
        index
            .map(|i| self.at(i).map(|v| v.mid.point_class()))
            .transpose()
            .map(|v| v.unwrap_or(PointClassType::Nothing))
    }
    pub fn set_crossing(
        &mut self,
        next: Option<usize>,
        prev: Option<usize>,
        enter: bool,
        handle: O,
        inside: PointClassType,
        preserve: bool,
    ) -> Result<()> {
        for (index, enter) in [(next, enter), (prev, !enter)] {
            if let Some(i) = index {
                let pc = self.at(i)?.mid.point_class();
                let class = if preserve && pc != PointClassType::Unknown {
                    pc
                } else if enter {
                    inside
                } else {
                    PointClassType::Nothing
                };
                self.at_mut(i)?
                    .mid
                    .set_class_object(class, if class == inside { Some(handle) } else { None });
            }
        }
        Ok(())
    }
    pub fn propagate(&mut self) -> Result<()> {
        let mut class = PointClassType::Unknown;
        let mut object = None;
        for i in self.intervals() {
            if i.mid.point_class() != PointClassType::Unknown {
                class = i.mid.point_class();
                object = i.mid.object();
                break;
            }
        }
        for index in 0..self.size() {
            let i = self.at_mut(index)?;
            if i.mid.point_class() == PointClassType::Unknown {
                i.mid.set_class_object(class, object);
            } else {
                class = i.mid.point_class();
                object = i.mid.object();
            }
            if i.mid.point_class() == PointClassType::Nothing {
                i.mid.set_class_object(PointClassType::Unknown, None);
            }
        }
        Ok(())
    }
}

/// What a free-standing curve is classified against.
#[derive(Clone, Copy)]
pub enum FreeTarget<'a> {
    Surface(&'a Surface),
    Volume(&'a Volume),
}

/// The geometry behind [`FreeHandle`]s (temporaries are resolved by this part's own
/// wrapper).
pub struct FreeGeometry<'a> {
    pub curve: &'a Curve,
    pub target: FreeTarget<'a>,
}

impl ClassGeometry<FreeHandle> for FreeGeometry<'_> {
    fn curve(&self, o: FreeHandle) -> Option<&Curve> {
        (o == FreeHandle::Curve).then_some(self.curve)
    }
    fn surface(&self, o: FreeHandle) -> Option<&Surface> {
        match (o, self.target) {
            (FreeHandle::Target, FreeTarget::Surface(s)) => Some(s),
            _ => None,
        }
    }
    fn volume(&self, o: FreeHandle) -> Option<&Volume> {
        match (o, self.target) {
            (FreeHandle::Target, FreeTarget::Volume(v)) => Some(v),
            _ => None,
        }
    }
    fn point(&self, _o: FreeHandle) -> Option<Point3> {
        None
    }
}

/// The interval parameter ranges of `cc`, in order (`GetSize` / `GetAt(ii).m_vInterval`).
pub fn interval_ranges(cc: &CurveClassification<FreeHandle>) -> Vec<Extent1d> {
    cc.intervals().iter().map(|i| i.interval).collect()
}
