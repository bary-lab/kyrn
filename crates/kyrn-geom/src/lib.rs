//! Kyrn Geometry: exact analytic 2D/3D curves, rational NURBS curves,
//! exact analytic STEP surfaces (Plane, Cylinder, Cone, Sphere, Torus,
//! Extruded, Revolved), and rational NURBS surfaces.

pub mod curve;
pub mod nurbs;
pub mod surface;

pub use curve::{Curve2D, Curve3D};
pub use nurbs::{NurbsCurve, NurbsSurface};
pub use surface::{AnalyticSurfaceExtrema, Surface, SurfaceKind};
