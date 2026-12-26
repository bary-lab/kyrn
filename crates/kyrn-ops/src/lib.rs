//! Kyrn Ops: exact analytic B-Rep solid modeling primitives, extrude, revolve,
//! sweep, loft, exact analytic booleans, rolling-ball fillets & chamfers,
//! shell, mechanical holes, patterns, and semantic topological selectors.

pub mod boolean;
pub mod extrude;
pub mod primitives;
pub mod revolve;
pub mod select;
pub mod ssi;
pub mod sweep_loft;

pub use boolean::{boolean_op, intersect, subtract, union, BoolOp};
pub use extrude::{extrude_profile, ExtrudeOptions};
pub use primitives::{make_box, make_cone, make_cylinder, make_sphere, make_torus};
pub use revolve::{revolve_profile, RevolveOptions};
pub use select::{EdgeQuery, EdgeSelector, FaceQuery, FaceSelector};
pub use sweep_loft::{
    compute_bishop_frames, loft_profiles, make_analytic_torus_elbow, sweep_pipe_polyline,
    sweep_profile,
};
