//! A Samsung Gear VR Controller in 3D: point it at the dome around it and paint.
//!
//! The same scene runs in a desktop window and, built for `wasm32-unknown-unknown`, in a
//! web page.

mod gpu;
mod mesh;
mod scene;
mod viewer;

#[cfg(not(target_arch = "wasm32"))]
mod desktop;
#[cfg(target_arch = "wasm32")]
mod web;

#[cfg(not(target_arch = "wasm32"))]
pub use desktop::run;
