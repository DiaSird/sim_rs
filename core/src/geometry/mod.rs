//! Closed triangle meshes for the aircraft surface.

mod builder;
mod mesh;

pub use builder::{Deflection, Moved, SurfaceModel, build_controlled, build_surface, build_wing};
pub(crate) use builder::{cowl_section, fuselage_section, wing_point};
pub(crate) use mesh::airfoil_point;
pub use mesh::{Part, TriMesh};
