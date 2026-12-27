//! Kyrn Sketch: 2D parametric sketch entities, Levenberg-Marquardt geometric
//! constraint solver, and exact closed-loop profile extraction (lines, arcs,
//! circles, NURBS splines) for Extrude, Revolve, Sweep, and Loft.

pub mod gears;
pub mod profile;
pub mod solver;

pub use gears::{internal_ring_gear_loop, internal_ring_gear_profile, involute_gear_loop, GearSpec};
pub use profile::{Loop2D, Profile2D, Segment2D};
pub use solver::{
    ArcId, CircleId, Constraint, ConstraintStatus, LineId, PtId, Sketch, SketchArc, SketchCircle,
    SketchLine, SketchPoint, SketchSpline, SolveReport, SplineId,
};
