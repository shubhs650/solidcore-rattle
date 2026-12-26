// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `measure` has in this crate, besides all that the crates below have under this name.
#![allow(deprecated)]

#[allow(unused_imports)]
use ::solidcore::methods::*;


use solidcore::curve::from_parameters;
use solidcore::error::EntityRef;
use solidcore::geom::attribute::{AttributeStore, ObjectKey};
use solidcore::geom::extent3d::Extent3d;
use solidcore::geom::object::Shape;
use solidcore::geom::tol::{
    brep_zone_tol_3d, context_xsect_tol_3d, tol_mul, xsect_tol_3d_from_zones, zone_tol3d,
    SmallTopoType,
};
use solidcore::heal::gap::GapFunction;
use solidcore::intersect::point_class::{PointClassType, PointClassification};
use solidcore::mass::integrator::properties::{
    brep_area_about, brep_area_about_prepared, brep_clearly_encloses_volume,
    brep_clearly_encloses_volume_prepared, brep_mass_properties_estimated,
    brep_mass_properties_estimated_prepared, edge_length, face_area, face_area_prepared,
    face_centroid, face_centroid_prepared, face_centroids_prepared, region_material, AreaAbout,
    EstimatedMassProperties, MassPropertyRequest, PropertyAttributes,
};
pub(crate) use solidcore::prism::measure::FaceRun;
pub(crate) use solidcore::prism::measure::StraightBy;
use solidcore::query::api_queries::{
    self as q, brep_bounding_box, brep_is_manifold_solid, brep_material_census,
    edge_face_gap_samples, edge_trim_gap_bound, face_internal_point, face_normal_at_edge,
};
use solidcore::query::brep::{BrepClassifier, BrepQuery, LazyBrep, LiveBrepObjects, Ray};
use solidcore::query::circle_edge;
use solidcore::query::face::p1 as face_p1;
use solidcore::query::face_normal_angle::{
    normal_angle_interval, normal_angle_interval_on_arcs, normal_angle_interval_on_rounds,
};
use solidcore::topology::brep::mirror::transform_matrix;
use solidcore::topology::brep::p3::{
    brep_copy_mapped, merge_brep, notify_serial, topology_ref, with_kernel_callbacks,
};
use solidcore::topology::brep::{
    outward_solid_failure, solid_allowing_kinks_failure, validity_allowing_kinks, KinkedValidity,
};
use solidcore::topology::edgeuse::p1 as eu1;
use solidcore::topology::face::p2::{self as face_p2, face_side_regions};
use solidcore::topology::face::p4 as face_p4;
use solidcore::topology::loopuse::loop_edges;
use solidcore::topology::proto_topology::p1::CopyBrepMap;
use solidcore::topology::{edge, face, vertex};
use solidcore::topology::{Brep, BrepId, EdgeId, FaceId, FaceuseId, RegionId, VertexId};
use solidcore::{Kernel, Point3, Vec3};
use crate::error::status;
use crate::order::{self, Order};
use crate::{Error, Result};
