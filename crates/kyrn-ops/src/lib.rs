//! Kyrn Ops: exact analytic B-Rep solid modeling primitives, extrude, revolve,
//! sweep, loft, exact analytic booleans, rolling-ball fillets & chamfers,
//! shell, mechanical holes, patterns, and semantic topological selectors.

pub mod extrude;
pub mod primitives;
pub mod revolve;
pub mod select;

pub use extrude::{extrude_profile, ExtrudeOptions};
pub use primitives::{make_box, make_cone, make_cylinder, make_sphere, make_torus};
pub use revolve::{revolve_profile, RevolveOptions};
pub use select::{EdgeQuery, EdgeSelector, FaceQuery, FaceSelector};
