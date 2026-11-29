//! A Samsung Gear VR Controller in 3D: point it at the dome around it and paint.

mod gpu;
mod mesh;
mod scene;

use std::fs::File;
use std::io::BufWriter;
use std::process::ExitCode;
use std::sync::Arc;
use std::time::{Duration, Instant};

use gearvr_controller::ble::{self, Event};
use gearvr_controller::sim::Simulator;
use tokio::runtime::Runtime;
use tokio::sync::mpsc::Receiver;
use winit::application::ApplicationHandler;
use winit::dpi::LogicalSize;
use winit::event::{ElementState, WindowEvent};
use winit::event_loop::{ActiveEventLoop, ControlFlow, EventLoop};
use winit::keyboard::{Key, NamedKey};
use winit::window::{Window, WindowId};

use gpu::Renderer;
use scene::{Frame, Scene, CAMERA};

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
    Simulated {
        controller: Simulator,
        started: Instant,
        announced: bool,
    },
}

impl Source {
    /// Hands over everything that has arrived since the last call.
    fn drain(&mut self, mut handle: impl FnMut(Event)) {
        match self {
            Source::Bluetooth(events) => {
                while let Ok(event) = events.try_recv() {
                    handle(event);
                }
            }
            Source::Simulated {
                controller,
                started,
                announced,
            } => {
                if !*announced {
                    *announced = true;
                    handle(connected());
                }
                while controller.elapsed() < started.elapsed().as_secs_f64() {
                    handle(Event::Packet(controller.next_packet()));
                }
            }
        }
    }
}

fn connected() -> Event {
    Event::Connected {
        name: Simulator::NAME.into(),
        battery: None,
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

fn main() -> ExitCode {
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
        Source::Simulated {
            controller: Simulator::new(),
            started: Instant::now(),
            announced: false,
        }
    } else {
        let _in_runtime = runtime.enter();
        Source::Bluetooth(ble::events())
    };
    let event_loop =
        EventLoop::new().map_err(|error| format!("Could not start the window system: {error}"))?;
    let mut viewer = Viewer {
        runtime,
        source,
        scene: Scene::new(),
        frame: Frame::default(),
        started: Instant::now(),
        display: None,
        title: String::new(),
        hidden: false,
        problem: None,
    };
    let run = event_loop.run_app(&mut viewer);

    // Letting go of the source tells the Bluetooth task to stop; give it a moment to disconnect cleanly.
    let Viewer {
        source, problem, ..
    } = viewer;
    drop(source);
    if !simulate {
        let_bluetooth_finish(runtime);
    }
    if let Some(problem) = problem {
        return Err(problem);
    }
    run.map_err(|error| format!("The window system stopped: {error}"))
}

/// The window and what draws into it.
struct Display {
    window: Arc<Window>,
    surface: wgpu::Surface<'static>,
    config: wgpu::SurfaceConfiguration,
    /// The format frames are drawn in: the surface's own, in its sRGB form.
    format: wgpu::TextureFormat,
    renderer: Renderer,
}

struct Viewer<'a> {
    runtime: &'a Runtime,
    source: Source,
    scene: Scene,
    frame: Frame,
    started: Instant,
    display: Option<Display>,
    title: String,
    /// True while the window cannot be drawn to, for example when it is covered or minimized.
    hidden: bool,
    /// Why the viewer is giving up, if it is.
    problem: Option<String>,
}

impl Viewer<'_> {
    fn open(&self, event_loop: &ActiveEventLoop) -> Result<Display, String> {
        let attributes = Window::default_attributes()
            .with_title(self.scene.title())
            .with_inner_size(LogicalSize::new(1120.0, 700.0));
        let window = Arc::new(
            event_loop
                .create_window(attributes)
                .map_err(|error| format!("Could not open a window: {error}"))?,
        );
        let instance = wgpu::Instance::new(wgpu::InstanceDescriptor::new_with_display_handle(
            Box::new(event_loop.owned_display_handle()),
        ));
        let surface = instance
            .create_surface(window.clone())
            .map_err(|error| format!("Could not draw to the window: {error}"))?;
        let (adapter, device, queue) = self
            .runtime
            .block_on(gpu::open(&instance, Some(&surface)))?;

        let size = window.inner_size();
        let mut config = surface
            .get_default_config(&adapter, size.width.max(1), size.height.max(1))
            .ok_or("The graphics device cannot draw to this window.")?;
        // Colours are worked out in linear light; an sRGB view has the GPU encode them for the screen.
        let format = config.format.add_srgb_suffix();
        if format != config.format {
            config.view_formats.push(format);
        }
        surface.configure(&device, &config);
        Ok(Display {
            window,
            surface,
            config,
            format,
            renderer: Renderer::new(device, queue, format),
        })
    }

    fn redraw(&mut self, event_loop: &ActiveEventLoop) {
        let Some(display) = &mut self.display else {
            return;
        };
        let (width, height) = (display.config.width, display.config.height);
        let aspect = width as f32 / height as f32;
        let now = self.started.elapsed().as_secs_f32();
        self.scene.build(now, aspect, &mut self.frame);

        let (texture, stale) = match display.surface.get_current_texture() {
            wgpu::CurrentSurfaceTexture::Success(texture) => (texture, false),
            wgpu::CurrentSurfaceTexture::Suboptimal(texture) => (texture, true),
            wgpu::CurrentSurfaceTexture::Outdated | wgpu::CurrentSurfaceTexture::Lost => {
                display
                    .surface
                    .configure(display.renderer.device(), &display.config);
                return;
            }
            wgpu::CurrentSurfaceTexture::Timeout | wgpu::CurrentSurfaceTexture::Occluded => {
                self.hidden = true;
                return;
            }
            wgpu::CurrentSurfaceTexture::Validation => {
                self.problem = Some("The graphics device rejected the window's surface.".into());
                event_loop.exit();
                return;
            }
        };
        self.hidden = false;
        let view = texture.texture.create_view(&wgpu::TextureViewDescriptor {
            format: Some(display.format),
            ..Default::default()
        });
        display.renderer.draw(
            &view,
            width,
            height,
            &CAMERA.view_projection(aspect),
            &self.frame,
        );
        display.window.pre_present_notify();
        display.renderer.present(texture);
        if stale {
            display
                .surface
                .configure(display.renderer.device(), &display.config);
        }
    }
}

impl ApplicationHandler for Viewer<'_> {
    fn resumed(&mut self, event_loop: &ActiveEventLoop) {
        if self.display.is_some() {
            return;
        }
        match self.open(event_loop) {
            Ok(display) => {
                display.window.request_redraw();
                self.display = Some(display);
            }
            Err(problem) => {
                self.problem = Some(problem);
                event_loop.exit();
            }
        }
    }

    fn window_event(&mut self, event_loop: &ActiveEventLoop, _: WindowId, event: WindowEvent) {
        match event {
            WindowEvent::CloseRequested => event_loop.exit(),
            WindowEvent::Resized(size) => {
                if let Some(display) = &mut self.display {
                    if size.width > 0 && size.height > 0 {
                        display.config.width = size.width;
                        display.config.height = size.height;
                        display
                            .surface
                            .configure(display.renderer.device(), &display.config);
                        display.window.request_redraw();
                    }
                }
            }
            WindowEvent::KeyboardInput { event, .. }
                if event.state == ElementState::Pressed && !event.repeat =>
            {
                match event.logical_key.as_ref() {
                    Key::Named(NamedKey::Escape) => event_loop.exit(),
                    Key::Character(key) => match key.to_lowercase().as_str() {
                        "q" => event_loop.exit(),
                        "r" => self.scene.recenter(),
                        "c" => self.scene.clear(),
                        _ => {}
                    },
                    _ => {}
                }
            }
            WindowEvent::RedrawRequested => self.redraw(event_loop),
            _ => {}
        }
    }

    fn about_to_wait(&mut self, event_loop: &ActiveEventLoop) {
        // Keep up with the controller even while the window is out of sight.
        let now = self.started.elapsed().as_secs_f32();
        let scene = &mut self.scene;
        self.source.drain(|event| scene.on_event(event, now));

        let Some(display) = &self.display else {
            return;
        };
        let title = self.scene.title();
        if title != self.title {
            display.window.set_title(&title);
            self.title = title;
        }
        // Drawing waits for the screen, which paces the loop. With nothing to draw to,
        // check back ten times a second instead of spinning.
        event_loop.set_control_flow(if self.hidden {
            ControlFlow::WaitUntil(Instant::now() + Duration::from_millis(100))
        } else {
            ControlFlow::Poll
        });
        display.window.request_redraw();
    }
}

/// Waits a moment so the Bluetooth task, told to stop, can disconnect cleanly.
fn let_bluetooth_finish(runtime: &Runtime) {
    // The timer has to be made inside the runtime, so it is made inside the block.
    runtime.block_on(async { tokio::time::sleep(Duration::from_millis(400)).await });
}

#[cfg(test)]
mod tests {
    use super::*;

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
