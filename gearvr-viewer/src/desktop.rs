//! The desktop app: a window, the command line, and the controller over Bluetooth.

use std::fs::File;
use std::future::Future;
use std::io::{BufWriter, LineWriter, Write};
use std::pin::Pin;
use std::process::ExitCode;
use std::time::{Duration, Instant};

use gearvr_controller::sim::Simulator;
use gearvr_controller::{ble, Event, Packet};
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

Usage: gearvr-viewer [--simulate] [--log FILE] [--record FILE]
       gearvr-viewer --screenshot FILE.png [--at SECONDS] [--size WIDTHxHEIGHT]

  --simulate          use a simulated controller instead of Bluetooth
  --log FILE          write what happens to FILE as it happens: the connection,
                      the title, and once a second where the controller points
                      and what is known about its magnetometer
  --record FILE       write every packet's sensor readings to FILE, as CSV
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

In the window: R recenters, C wipes the drawing, Q or Esc quits. M turns the
magnetometer off or on; it keeps the heading from drifting once the controller
has been turned about for a few seconds, and the title says how far along that is.
Wake the controller by pressing any button on it.";

/// Where controller events come from.
enum Source {
    Bluetooth(Receiver<Event>),
    Simulated(Simulated),
}

/// What the app writes down while it runs, when the command line asks for it.
struct Notes {
    log: Option<LineWriter<File>>,
    record: Option<BufWriter<File>>,
    started: Instant,
    /// When the next line about the scene is due, in seconds since the start.
    scene_due: f32,
    /// Packets since the last line about the scene.
    packets: u32,
}

impl Notes {
    fn open(log: Option<&str>, record: Option<&str>) -> Result<Notes, String> {
        let create = |path: &str| {
            File::create(path).map_err(|error| format!("Could not write to {path}: {error}"))
        };
        let mut record = record.map(create).transpose()?.map(BufWriter::new);
        if let Some(record) = &mut record {
            let samples: String = (1..=3)
                .map(|n| format!("t{n}_us,gx{n},gy{n},gz{n},ax{n},ay{n},az{n},"))
                .collect();
            // A file that cannot be written is found out when it is opened; after that the
            // notes never get in the app's way.
            let _ = writeln!(record, "{samples}mx,my,mz");
        }
        Ok(Notes {
            log: log.map(create).transpose()?.map(LineWriter::new),
            record,
            started: Instant::now(),
            scene_due: 0.0,
            packets: 0,
        })
    }

    fn say(&mut self, text: &str) {
        if let Some(log) = &mut self.log {
            let _ = writeln!(log, "{:8.2}  {text}", self.started.elapsed().as_secs_f32());
        }
    }

    fn on_event(&mut self, event: &Event) {
        match event {
            Event::Packet(packet) => {
                self.packets += 1;
                if let Some(record) = &mut self.record {
                    let _ = writeln!(record, "{}", row(packet));
                }
            }
            Event::Searching => self.say("searching for a controller"),
            Event::Connected { name, battery } => match battery {
                Some(battery) => self.say(&format!("connected to {name}, battery {battery}%")),
                None => self.say(&format!("connected to {name}")),
            },
            Event::Disconnected => self.say("disconnected"),
            Event::Error(problem) => self.say(&format!("problem: {problem}")),
        }
    }

    /// Once a second, writes down where the scene stands and puts the recording on disk,
    /// so that little is lost if the app is stopped from outside.
    fn on_frame(&mut self, scene: &Scene) {
        let now = self.started.elapsed().as_secs_f32();
        if now < self.scene_due {
            return;
        }
        self.scene_due = now + 1.0;
        let packets = std::mem::take(&mut self.packets);
        if let Some(record) = &mut self.record {
            let _ = record.flush();
        }
        if self.log.is_some() {
            self.say(&format!("{packets} packets | {}", scene.diagnostics()));
        }
    }
}

/// One packet's sensor readings as a line of CSV, in the order of the header `Notes` writes.
fn row(packet: &Packet) -> String {
    let mut row = String::new();
    for sample in &packet.samples {
        let ([gx, gy, gz], [ax, ay, az]) = (sample.gyro, sample.accel);
        row += &format!("{},{gx},{gy},{gz},{ax},{ay},{az},", sample.timestamp_us);
    }
    let [mx, my, mz] = packet.mag;
    row + &format!("{mx},{my},{mz}")
}

/// The desktop's side of the viewer.
struct Desktop<'a> {
    runtime: &'a Runtime,
    source: Source,
    notes: Notes,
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
        let Desktop { source, notes, .. } = self;
        let mut take = |event: Event| {
            notes.on_event(&event);
            scene.on_event(event, now);
        };
        match source {
            Source::Bluetooth(events) => {
                while let Ok(event) = events.try_recv() {
                    take(event);
                }
            }
            Source::Simulated(simulated) => simulated.drain(take),
        }
        self.notes.on_frame(scene);
    }

    fn show_title(&mut self, window: &Window, title: &str) {
        window.set_title(title);
        self.notes.say(&format!("title: {title}"));
    }
}

struct Options {
    simulate: bool,
    log: Option<String>,
    record: Option<String>,
    screenshot: Option<String>,
    at: f64,
    size: (u32, u32),
}

fn parse(mut args: impl Iterator<Item = String>) -> Result<Option<Options>, String> {
    let mut options = Options {
        simulate: false,
        log: None,
        record: None,
        screenshot: None,
        at: 82.9,
        size: (1440, 900),
    };
    while let Some(arg) = args.next() {
        let mut value = |what: &str| args.next().ok_or(format!("{arg} needs {what}."));
        match arg.as_str() {
            "--simulate" => options.simulate = true,
            "--log" => options.log = Some(value("a file name")?),
            "--record" => options.record = Some(value("a file name")?),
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
    if options.screenshot.is_some() && (options.log.is_some() || options.record.is_some()) {
        return Err("--log and --record go with the window, not with --screenshot.".into());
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
        None => Notes::open(options.log.as_deref(), options.record.as_deref())
            .and_then(|notes| window(&runtime, options.simulate, notes)),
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
fn window(runtime: &Runtime, simulate: bool, notes: Notes) -> Result<(), String> {
    let source = if simulate {
        Source::Simulated(Simulated::new())
    } else {
        let _in_runtime = runtime.enter();
        Source::Bluetooth(ble::events())
    };
    let event_loop = EventLoop::<Opened>::with_user_event()
        .build()
        .map_err(|error| format!("Could not start the window system: {error}"))?;
    let desktop = Desktop {
        runtime,
        source,
        notes,
    };
    let mut viewer = Viewer::new(desktop, event_loop.create_proxy());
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
    fn the_notes_tell_what_happened_and_keep_every_reading() {
        let folder = std::env::temp_dir();
        let name = |kind: &str| folder.join(format!("gearvr-notes-{}-{kind}", std::process::id()));
        let (log, record) = (name("log"), name("record"));
        let mut notes = Notes::open(log.to_str(), record.to_str()).unwrap();

        let mut scene = Scene::new();
        let mut controller = Simulator::new();
        let mut events = vec![Event::Searching, connected()];
        events.extend((0..10).map(|_| Event::Packet(controller.next_packet())));
        events.push(Event::Disconnected);
        for event in events {
            notes.on_event(&event);
            scene.on_event(event, 0.0);
            notes.on_frame(&scene);
        }
        drop(notes);

        let log_text = std::fs::read_to_string(&log).unwrap();
        let record_text = std::fs::read_to_string(&record).unwrap();
        let _ = (std::fs::remove_file(&log), std::fs::remove_file(&record));

        let lines: Vec<&str> = log_text.lines().map(|line| line[8..].trim()).collect();
        assert_eq!(lines[0], "searching for a controller");
        assert_eq!(lines[1], "0 packets | no data");
        assert_eq!(lines[2], format!("connected to {}", Simulator::NAME));
        assert_eq!(lines[3], "disconnected");

        // A header and one row of 3 x 7 + 3 numbers for each packet.
        let rows: Vec<&str> = record_text.lines().collect();
        assert_eq!(rows.len(), 11);
        assert!(rows[0].starts_with("t1_us,gx1,") && rows[0].ends_with(",mx,my,mz"));
        for row in rows {
            assert_eq!(row.split(',').count(), 24, "{row}");
        }
    }

    #[test]
    fn the_recording_reaches_the_disk_while_the_app_runs() {
        let path = std::env::temp_dir().join(format!("gearvr-notes-{}-live", std::process::id()));
        let mut notes = Notes::open(None, path.to_str()).unwrap();
        notes.on_event(&Event::Packet(Simulator::new().next_packet()));
        notes.on_frame(&Scene::new());
        let written = std::fs::read_to_string(&path).unwrap();
        drop(notes);
        let _ = std::fs::remove_file(&path);
        assert_eq!(written.lines().count(), 2);
    }

    #[test]
    fn notes_are_refused_with_a_screenshot() {
        let args = ["--screenshot", "a.png", "--record", "r.csv"];
        let problem = parse(args.into_iter().map(String::from)).err().unwrap();
        assert!(problem.starts_with("--log and --record go with the window"));
    }

    #[test]
    fn a_log_that_cannot_be_written_stops_the_app_at_the_start() {
        let problem = Notes::open(Some("/no/such/folder/log"), None)
            .err()
            .unwrap();
        assert!(problem.starts_with("Could not write to /no/such/folder/log"));
    }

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
