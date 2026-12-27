//! Kyrn B-Rep: canonical topological data structure (`Vertex`, `Edge`, `Wire`,
//! `Loop`, `Face`, `Shell`, `Solid`), Euler-Poincaré & manifold validator,
//! exact analytic point-in-solid & raycasting, exact surface-quadrature mass
//! properties, and curvature-adaptive watertight tessellation.

pub mod classify;
pub mod heal;
pub mod mass;
pub mod tessellate;
pub mod topology;
pub mod validate;

pub use classify::{BvhNode, FaceAccel, PointClass, RayHit, RayIndex};
pub use heal::{heal_brep, HealReport};
pub use mass::MassProperties;
pub use tessellate::{TessellationConfig, TriMesh};
pub use topology::{
    BRep, Edge, EdgeId, Face, FaceId, FeatureTag, Loop, LoopId, OrientedEdge, Shell, ShellId,
    Solid, SolidId, Vertex, VertexId, Wire, WireId,
};
pub use validate::TopologyReport;
