//! Kyrn Render: Pure-Rust PBR Studio & Technical CAD Renderer (Cook-Torrance GGX,
//! 2x2 SSAA, SSAO, B-Rep feature-edge overlay, cutaway sections, 4-view sheets, PNG encoder).

pub mod png;
pub mod renderer;

pub use png::encode_png_rgb;
pub use renderer::{
    render_assembly_quad_sheet, render_assembly_view, render_quad_sheet, render_view, CameraPreset,
    MaterialPreset, RenderConfig, RgbImage,
};
