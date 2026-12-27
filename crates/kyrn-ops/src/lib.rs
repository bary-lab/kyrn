//! Kyrn Ops: exact analytic B-Rep solid modeling primitives, extrude, revolve,
//! sweep, loft, exact analytic booleans, rolling-ball fillets & chamfers,
//! shell, mechanical holes, patterns, and semantic topological selectors.

pub mod assembly;
pub mod boolean;
pub mod dfm;
pub mod draft_helix;
pub mod estimate;
pub mod extrude;
pub mod features;
pub mod fillet;
pub mod hardware;
pub mod inertia;
pub mod primitives;
pub mod revolve;
pub mod select;
pub mod sheet_metal;
pub mod ssi;
pub mod sweep_loft;

pub use assembly::{
    bom_items_to_csv, bom_items_to_json, bom_items_to_markdown, density_g_cm3, material_step_rgb,
    single_part_bom, Assembly, AssemblyMate, AssemblyPart, BomItem, ClashReport, ClashStatus,
    KinematicJoint, KinematicJointKind, MateKind,
};
pub use boolean::{boolean_op, intersect, subtract, union, BoolOp};
pub use dfm::{
    run_assembly_dfm_audit, run_dfm_audit, AssemblyDfmReport, DfmFinding, DfmProcess, DfmReport,
    DfmSeverity,
};
pub use draft_helix::{
    draft_solid, make_helical_gear, make_helical_spring, make_internal_ring_gear,
    make_iso_metric_thread, sweep_helix, twist_extrude_loop,
};
pub use estimate::{
    estimate_assembly_manufacturing, estimate_manufacturing, AssemblyEstimate, EstimateMaterial,
    EstimateProcess, ManufacturingEstimate, MaterialProps,
};
pub use extrude::{extrude_profile, ExtrudeOptions};
pub use features::{
    add_hole, circular_pattern_solid, linear_pattern_solid, make_hole_tool, make_rib,
    make_rib_3pts, mirror_brep, mirror_solid, pattern_circular_subtract, pattern_circular_union,
    pattern_linear_subtract, pattern_linear_union, shell_solid, HoleSpec, MirrorPlane,
};
pub use fillet::{
    chamfer_edges, chamfer_edges_angle, chamfer_edges_asymmetric, fillet_edge_variable_radius,
    fillet_edges, BlendKind,
};
pub use hardware::{
    lookup_ball_bearing, lookup_iso_metric, make_ball_bearing, make_iso_bolt, make_iso_nut,
    make_iso_washer, make_keyway_shaft, BallBearingSpec, IsoMetricSpec, ISO_BEARING_TABLE,
    ISO_METRIC_TABLE,
};
pub use inertia::{
    compute_assembly_inertia, compute_rigid_body_inertia, signed_tetrahedron_inertia,
    AssemblyInertia, InertiaTensor, RigidBodyInertia,
};
pub use primitives::{make_box, make_cone, make_cylinder, make_sphere, make_torus};
pub use revolve::{revolve_profile, RevolveOptions};
pub use select::{EdgeQuery, EdgeSelector, FaceQuery, FaceSelector};
pub use sheet_metal::{
    compute_flat_pattern, make_sheet_metal_part, BendFlange, FlatBendLine, FlatPattern, SheetHole,
    SheetMetalSpec,
};
pub use sweep_loft::{
    compute_bishop_frames, loft_profiles, make_analytic_torus_elbow, sweep_pipe_polyline,
    sweep_profile,
};
