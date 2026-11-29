//! The desktop app: a window, the command line, and the controller over Bluetooth.

use std::fs::File;
use std::future::Future;
use std::io::BufWriter;
use std::pin::Pin;
use std::process::ExitCode;
use std::time::Duration;

use gearvr_controller::sim::Simulator;
use gearvr_controller::{ble, Event};
use tokio::runtime::Runtime;
use tokio::sync::mpsc::Receiver;
use winit::dpi::LogicalSize;
use winit::event_loop::{ControlFlow, EventLoop};
use winit::window::{Window, WindowAttributes};

use crate::gpu::{self, Renderer};
use crate::scene::{Frame, Scene, CAMERA};
use crate::viewer::{connected, Opened, Platform, Simulated, Viewer};

const HELP: &str = "\
A Samsung Gear VR Controller in 3D. Point it and paint on the dome around it.

Usage: gearvr-viewer [--simulate]
       gearvr-viewer --screenshot FILE.png [--at SECONDS] [--size WIDTHxHEIGHT]

  --simulate          use a simulated controller instead of Bluetooth
  --screenshot FILE   draw the simulated controller once, without a window,
                      and save the picture as a PNG
  --at SECONDS        how far into the simulation the picture is taken (default 82.9)
  --size WxH          the picture's size in pixels (default 1440x900)
  -h, --help          show this help

On the controller:
  trigger             paint while held
  touchpad click      next colour
  volume up / down    bigger / smaller brush
  hold Back           wipe the drawing
  Home                make where it points the new straight ahead

In the window: R recenters, C wipes the drawing, Q or Esc quits.
Wake the controller by pressing any button on it.";

/// Where controller events come from.
enum Source {
    Bluetooth(Receiver<Event>),
    Simulated(Simulated),
}

/// The desktop's side of the viewer.
struct Desktop<'a> {
    runtime: &'a Runtime,
    source: Source,
}

impl Platform for Desktop<'_> {
    const CAN_QUIT: bool = true;
    const BETWEEN_FRAMES: ControlFlow = ControlFlow::Poll;

    fn window(&self, title: &str) -> Result<WindowAttributes, String> {
        Ok(Window::default_attributes()
            .with_title(title)
            .with_inner_size(LogicalSize::new(1120.0, 700.0)))
    }

    fn start(&self, work: Pin<Box<dyn Future<Output = ()>>>) {
        self.runtime.block_on(work);
    }

    fn update(&mut self, scene: &mut Scene, now: f32) {
        match &mut self.source {
            Source::Bluetooth(events) => {
                while let Ok(event) = events.try_recv() {
                    scene.on_event(event, now);
                }
            }
            Source::Simulated(simulated) => simulated.drain(|event| scene.on_event(event, now)),
        }
    }

    fn show_title(&mut self, window: &Window, title: &str) {
        window.set_title(title);
    }
}

struct Options {
    simulate: bool,
    screenshot: Option<String>,
    at: f64,
    size: (u32, u32),
}

fn parse(mut args: impl Iterator<Item = String>) -> Result<Option<Options>, String> {
    let mut options = Options {
        simulate: false,
        screenshot: None,
        at: 82.9,
        size: (1440, 900),
    };
    while let Some(arg) = args.next() {
        let mut value = |what: &str| args.next().ok_or(format!("{arg} needs {what}."));
        match arg.as_str() {
            "--simulate" => options.simulate = true,
            "--screenshot" => options.screenshot = Some(value("a file name")?),
            "--at" => {
                let text = value("a number of seconds")?;
                options.at = text
                    .parse()
                    .ok()
                    .filter(|at: &f64| (0.0..=3600.0).contains(at))
                    .ok_or(format!("--at takes seconds from 0 to 3600, not {text:?}."))?;
            }
            "--size" => {
                let text = value("a size such as 1440x900")?;
                options.size = text
                    .split_once('x')
                    .and_then(|(w, h)| Some((w.parse().ok()?, h.parse().ok()?)))
                    .filter(|(w, h)| (16..=8192).contains(w) && (16..=8192).contains(h))
                    .ok_or(format!(
                        "--size takes WIDTHxHEIGHT with each from 16 to 8192, not {text:?}."
                    ))?;
            }
            "-h" | "--help" => return Ok(None),
            other => return Err(format!("Unknown option {other:?}.")),
        }
    }
    Ok(Some(options))
}

/// Runs the app as the command line asks and says how it went.
pub fn run() -> ExitCode {
    let options = match parse(std::env::args().skip(1)) {
        Ok(Some(options)) => options,
        Ok(None) => {
            println!("{HELP}");
            return ExitCode::SUCCESS;
        }
        Err(problem) => {
            eprintln!("{problem}\n\n{HELP}");
            return ExitCode::from(2);
        }
    };

    // Bluetooth and the GPU's start-up run on tokio; this thread owns the window.
    let runtime = match tokio::runtime::Builder::new_multi_thread()
        .worker_threads(2)
        .enable_all()
        .build()
    {
        Ok(runtime) => runtime,
        Err(error) => {
            eprintln!("Could not start the async runtime: {error}");
            return ExitCode::FAILURE;
        }
    };

    let result = match &options.screenshot {
        Some(path) => screenshot(&runtime, path, options.at, options.size),
        None => window(&runtime, options.simulate),
    };
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(problem) => {
            eprintln!("{problem}");
            ExitCode::FAILURE
        }
    }
}

/// Draws the simulated controller `at` seconds in and saves the picture.
fn screenshot(
    runtime: &Runtime,
    path: &str,
    at: f64,
    (width, height): (u32, u32),
) -> Result<(), String> {
    let mut scene = Scene::new();
    let mut controller = Simulator::new();
    scene.on_event(connected(), 0.0);
    while controller.elapsed() < at {
        let packet = controller.next_packet();
        scene.on_event(Event::Packet(packet), controller.elapsed() as f32);
    }
    let aspect = width as f32 / height as f32;
    let mut frame = Frame::default();
    scene.build(controller.elapsed() as f32, aspect, &mut frame);

    let instance = wgpu::Instance::new(wgpu::InstanceDescriptor::new_without_display_handle());
    let (_, device, queue) = runtime.block_on(gpu::open(&instance, None))?;
    let mut renderer = Renderer::new(device, queue, gpu::PICTURE_FORMAT);
    let pixels = renderer.capture(width, height, &CAMERA.view_projection(aspect), &frame)?;

    // The picture has no see-through parts, so the file needs no alpha.
    let opaque: Vec<u8> = pixels
        .as_chunks::<4>()
        .0
        .iter()
        .flat_map(|pixel| [pixel[0], pixel[1], pixel[2]])
        .collect();
    let save = || -> Result<(), png::EncodingError> {
        let mut encoder = png::Encoder::new(BufWriter::new(File::create(path)?), width, height);
        encoder.set_color(png::ColorType::Rgb);
        encoder.set_depth(png::BitDepth::Eight);
        let mut writer = encoder.write_header()?;
        writer.write_image_data(&opaque)?;
        writer.finish()
    };
    save().map_err(|error| format!("Could not save {path}: {error}"))?;
    println!("Saved {path} ({width}x{height}, {at} s into the simulation).");
    Ok(())
}

/// Opens the window and runs until it is closed.
fn window(runtime: &Runtime, simulate: bool) -> Result<(), String> {
    let source = if simulate {
        Source::Simulated(Simulated::new())
    } else {
        let _in_runtime = runtime.enter();
        Source::Bluetooth(ble::events())
    };
    let event_loop = EventLoop::<Opened>::with_user_event()
        .build()
        .map_err(|error| format!("Could not start the window system: {error}"))?;
    let mut viewer = Viewer::new(Desktop { runtime, source }, event_loop.create_proxy());
    let run = event_loop.run_app(&mut viewer);

    // Letting go of the source tells the Bluetooth task to stop; give it a moment to disconnect cleanly.
    let (desktop, problem) = viewer.finish();
    drop(desktop);
    if !simulate {
        let_bluetooth_finish(runtime);
    }
    if let Some(problem) = problem {
        return Err(problem);
    }
    run.map_err(|error| format!("The window system stopped: {error}"))
}

/// Waits a moment so the Bluetooth task, told to stop, can disconnect cleanly.
fn let_bluetooth_finish(runtime: &Runtime) {
    // The timer has to be made inside the runtime, so it is made inside the block.
    runtime.block_on(async { tokio::time::sleep(Duration::from_millis(400)).await });
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Instant;

    #[test]
    fn the_wait_at_exit_runs_from_a_thread_outside_the_runtime() {
        let runtime = tokio::runtime::Builder::new_multi_thread()
            .worker_threads(1)
            .enable_all()
            .build()
            .unwrap();
        let before = Instant::now();
        let_bluetooth_finish(&runtime);
        assert!(before.elapsed() >= Duration::from_millis(300));
    }
}
