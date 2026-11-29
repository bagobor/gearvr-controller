//! The desktop app. The browser build uses the library instead and has no use for this.

#[cfg(not(target_arch = "wasm32"))]
fn main() -> std::process::ExitCode {
    gearvr_viewer::run()
}

#[cfg(target_arch = "wasm32")]
fn main() {}
