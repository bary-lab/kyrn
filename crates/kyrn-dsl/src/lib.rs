//! Kyrn DSL: Compact AI-Native Parametric Mechanical CAD Language with units,
//! 2D constrained sketches, semantic face/edge selectors, pipe chains, and patterns.

pub mod eval;
pub mod lexer;
pub mod parser;

pub use eval::{
    eval_script, eval_script_cached, global_cache_stats, CacheStats, EvalCache, EvalOutput,
    FeatureRecord,
};
pub use parser::{parse_program, Program};
