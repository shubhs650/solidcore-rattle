# Parity of cad-geom

Written by `tools/parity/parity cad-geom --seeds 200`. Each public function was called with the same
random arguments in the pinned Rust version and in the port, and the results compared bit for bit.

- Functions, methods and JSON forms found: 972
- Compared: 924
- Cases with a result: 179,657; that panic in the Rust version: 19; with no arguments to give: 5,107; that take too long: 17
- Different: none

## Not compared

- the type `cad_geom::carried::Stations`: the trait bound `cad_geom::carried::Station: Vary` is not satisfied
- the type `cad_geom::ring::Chain<T,E>#0`: the associated function or constant `new` exists for struct `cad_geom::ring::Chain<u32, u32>`, but its trait bounds were not satisfied
- `cad_geom::forms::Vec3::dot`: cannot find trait `VecMaths` in this scope
- `cad_geom::forms::Vec3::cross`: cannot find trait `VecMaths` in this scope
- `cad_geom::forms::Vec3::len`: cannot find trait `VecMaths` in this scope
- `cad_geom::forms::Vec3::normalized`: cannot find trait `VecMaths` in this scope
- `cad_geom::interval::ray_bounds`: cannot find type `I` in this scope
- `cad_geom::retained_triangle::stable_packed_winding`: cannot find type `Packed` in this scope
- `cad_geom::carried::Station::point`: the trait bound `cad_geom::carried::Station: Vary` is not satisfied
- `cad_geom::carried::rail_knots`: the trait bound `&[cad_geom::carried::Station]: Vary` is not satisfied
- `cad_geom::carried::rail`: the trait bound `&[cad_geom::carried::Station]: Vary` is not satisfied
- `cad_geom::constraint::values::of`: type annotations needed for `cad_geom::constraint::V<_>`
- `cad_geom::drawing_break::placed::Placement::new`: `cad_geom::drawing_break::placed::Placement` doesn't implement `Debug`
- `cad_geom::endpoint_incidence::EndpointIncidence2::new`: `cad_geom::endpoint_incidence::EndpointIncidence2` doesn't implement `Debug`
- `cad_geom::hash::BitsHasher::finish`: the trait bound `cad_geom::hash::BitsHasher: Vary` is not satisfied
- `cad_geom::hash::BitsHasher::write`: the trait bound `cad_geom::hash::BitsHasher: Vary` is not satisfied
- `cad_geom::hash::BitsHasher::write_u64`: the trait bound `cad_geom::hash::BitsHasher: Vary` is not satisfied
- `cad_geom::hash::BitsHasher::write_u32`: the trait bound `cad_geom::hash::BitsHasher: Vary` is not satisfied
- `cad_geom::hash::BitsHasher::write_usize`: the trait bound `cad_geom::hash::BitsHasher: Vary` is not satisfied
- `cad_geom::in_line::in_line_reach`: `u32` is not an iterator
- `cad_geom::loop_flatten::flatten_closed_loops`: mismatched types
- `cad_geom::path::DashPhase::end`: the trait bound `cad_geom::path::DashPhase: Vary` is not satisfied
- `cad_geom::path::DashPhase::reset`: the trait bound `cad_geom::path::DashPhase: Vary` is not satisfied
- `cad_geom::path::DashPhase::advance`: the trait bound `cad_geom::path::DashPhase: Vary` is not satisfied
- `cad_geom::placement3::scale_points`: type mismatch resolving `<IntoIter<&Vec3> as IntoIterator>::Item == &mut Vec3`
- `cad_geom::placement3::place_points`: type mismatch resolving `<IntoIter<&Vec3> as IntoIterator>::Item == &mut Vec3`
- `cad_geom::plane_geom::Plane::from_normal`: the trait bound `cad_values::Vec3: From<u32>` is not satisfied
- `cad_geom::profile::PreparedRegion2<'_>::contains`: the trait bound `cad_geom::profile::PreparedRegion2<'_>: Vary` is not satisfied
- `cad_geom::random_shapes::Shape (JSON)`: the trait bound `cad_geom::random_shapes::Shape: serde::Deserialize<'de>` is not satisfied
- `cad_geom::ray_frame::RayFrame::new`: `cad_geom::ray_frame::RayFrame` doesn't implement `Debug`
- `cad_geom::ribbon::Lay::length`: the trait bound `cad_geom::ribbon::Lay: Vary` is not satisfied
- `cad_geom::ribbon::Lay::twisted`: the trait bound `cad_geom::ribbon::Lay: Vary` is not satisfied
- `cad_geom::ribbon::Lay::station`: the trait bound `cad_geom::ribbon::Lay: Vary` is not satisfied
- `cad_geom::ribbon::Lay::station_at`: the trait bound `cad_geom::ribbon::Lay: Vary` is not satisfied
- `cad_geom::ribbon::Lay::stations`: the trait bound `cad_geom::ribbon::Lay: Vary` is not satisfied
- `cad_geom::ring::Chain<T,E>::new`: the associated function or constant `new` exists for struct `cad_geom::ring::Chain<u32, u32>`, but its trait bounds were not satisfied
- `cad_geom::ring::Chain<T,E>::edges`: the associated function or constant `edges` exists for struct `cad_geom::ring::Chain<u32, u32>`, but its trait bounds were not satisfied
- `cad_geom::ring::Chain<T,E>::into_vec`: the associated function or constant `into_vec` exists for struct `cad_geom::ring::Chain<u32, u32>`, but its trait bounds were not satisfied
- `cad_geom::ring::Ring<T>::corners`: the trait bound `cad_geom::ring::Chain<u32, cad_geom::ring::Closed>: Vary` is not satisfied
- `cad_geom::ring::Path<T>::close`: the trait bound `cad_geom::ring::Chain<u32, cad_geom::ring::Open>: Vary` is not satisfied
- `cad_geom::ring::Chain<Vec2,E>::bounds`: the trait bound `cad_geom::ring::Chain<cad_values::Vec2, u32>: Vary` is not satisfied
- `cad_geom::ring::Ring<P>::signed_area`: the trait bound `cad_geom::ring::Chain<u32, cad_geom::ring::Closed>: Vary` is not satisfied
- `cad_geom::ring::Ring<P>::contains`: the trait bound `cad_geom::ring::Chain<u32, cad_geom::ring::Closed>: Vary` is not satisfied
- `cad_geom::ring::Ring<Vec3>::area_vector`: the trait bound `cad_geom::ring::Chain<cad_values::Vec3, cad_geom::ring::Closed>: Vary` is not satisfied
- `cad_geom::sheet_crossing::crossings_on_grid`: the trait bound `u32: SheetQueries` is not satisfied
- `cad_geom::vec_geom::Vec3::dot`: the trait bound `cad_values::Vec3: From<u32>` is not satisfied
- `cad_geom::vec_geom::Vec3::cross`: the trait bound `cad_values::Vec3: From<u32>` is not satisfied
- `cad_geom::ring::Chain<T,E>::deref`: the trait bound `cad_geom::ring::Chain<u32, u32>: Vary` is not satisfied
- `cad_geom::ring::Chain<T,E>::into_iter`: the trait bound `cad_geom::ring::Chain<u32, u32>: Vary` is not satisfied
- `cad_geom::ring::&'aChain<T,E>::into_iter`: the trait bound `cad_geom::ring::Chain<u32, u32>: Vary` is not satisfied

## Compared, but every case gave the same result

- `cad_geom::affine::recenter_pair`
- `cad_geom::annotation::TextFrame::extent`
- `cad_geom::arc_plane::arc_sense_in_plane`
- `cad_geom::cage_symmetry::partners`
- `cad_geom::eigen::symmetric3`
- `cad_geom::forms::cut_to`
- `cad_geom::forms::aligned_to_frame`
- `cad_geom::forms::circle_on_frame`
- `cad_geom::forms::circle_on_tube`
- `cad_geom::forms::circle_tube_on_grid`
- `cad_geom::frame::proper_axes`
- `cad_geom::loop_lines::loop_circle`
- `cad_geom::mass::closed_mesh_mass_properties`
- `cad_geom::numbered::continues_straight`
- `cad_geom::offset_ends::cut_back_free_ends`
- `cad_geom::placed_copy::mesh_is_placed_copy`
- `cad_geom::plane_geom::same_cut`
- `cad_geom::rigid::Rigid2::shift`
- `cad_geom::rigid::Rigid3::frame`
- `cad_geom::rolling_circle::rolling_circle_cut`
- `cad_geom::simple_region::prism_proven`
- `cad_geom::simple_region::proven_simple`
- `cad_geom::sketch::same_closed_arc_circle`
- `cad_geom::sketch::closed_arc_circle`
- `cad_geom::symmetry::MirrorPlane::mapped`
- `cad_geom::values::Aabb3::contains`
- `cad_geom::vector::signed_unit_angle`
