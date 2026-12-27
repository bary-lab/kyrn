//! Kyrn IO: True Analytic ISO-10303-21 STEP AP214/AP242 exporter & conformance validator,
//! curvature-adaptive STL / 3MF / GLB exporters, analytic HLR DXF & 4-view ISO SVG engineering drawings.

pub mod deflate_zip;
pub mod drawing;
pub mod mesh_io;
pub mod step;
pub mod step_import;
pub mod urdf;
pub mod viewer;

pub use drawing::{
    export_assembly_exploded_bom_svg, export_dxf, export_dxf_section, export_svg_4view,
    export_svg_4view_section, project_brep_hlr, project_brep_section_aa, AssemblyBomRow,
    AssemblyDrawingPart, OrthoView, ProjectedView, SectionView,
};
pub use mesh_io::{export_3mf, export_glb, export_stl_ascii, export_stl_binary};
pub use step::{
    export_step, export_step_assembly, export_step_assembly_styled, validate_step,
    StepAssemblyPart, StepAudit, StepSchema,
};
pub use step_import::{import_step, import_step_healed};
pub use urdf::{export_urdf, UrdfExportReport, UrdfJointKind, UrdfJointSpec, UrdfLinkSpec};
pub use viewer::{
    build_viewer_scene_json, export_assembly_html_viewer, export_assembly_html_viewer_opts,
    export_html_viewer, ViewerOptions, ViewerPart,
};
