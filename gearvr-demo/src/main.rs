//! Live view of a Samsung Gear VR Controller in the terminal.

mod app;
mod ui;

use std::io::{self, IsTerminal, Write};
use std::process::ExitCode;
use std::time::{Duration, Instant};

use gearvr_controller::ble::{self, Event};
use gearvr_controller::sim::Simulator;
use ratatui::crossterm::event::{self, KeyCode, KeyEventKind, KeyModifiers};
use tokio::runtime::Runtime;
use tokio::sync::mpsc::Receiver;

use app::{App, Link};

const HELP: &str = "\
Live view of a Samsung Gear VR Controller.

Usage: gearvr-demo [--simulate] [--plain]

  --simulate   use a simulated controller instead of Bluetooth
  --plain      print readings as lines of text instead of the full-screen view
  -h, --help   show this help

Wake the controller by pressing any button on it. In the full-screen view,
q quits, r recenters the heading and m turns the magnetometer off or on.

The magnetometer keeps the heading from drifting. It needs a few seconds of
turning the controller about before it can; the top line says how far along
that is.";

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
                    handle(Event::Connected {
                        name: Simulator::NAME.into(),
                        battery: None,
                    });
                }
                while controller.elapsed() < started.elapsed().as_secs_f64() {
                    handle(Event::Packet(controller.next_packet()));
                }
            }
        }
    }
}

fn main() -> ExitCode {
    let (mut simulate, mut plain) = (false, false);
    for arg in std::env::args().skip(1) {
        match arg.as_str() {
            "--simulate" => simulate = true,
            "--plain" => plain = true,
            "-h" | "--help" => {
                println!("{HELP}");
                return ExitCode::SUCCESS;
            }
            other => {
                eprintln!("Unknown option {other:?}.\n\n{HELP}");
                return ExitCode::from(2);
            }
        }
    }
    if !plain && !io::stdout().is_terminal() {
        eprintln!(
            "The full-screen view needs a terminal. Add --plain to print text lines instead."
        );
        return ExitCode::from(2);
    }

    // The Bluetooth work runs on tokio's threads; this thread only draws and reads keys.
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
    let source = if simulate {
        Source::Simulated {
            controller: app::simulator(),
            started: Instant::now(),
            announced: false,
        }
    } else {
        let _in_runtime = runtime.enter();
        Source::Bluetooth(ble::events())
    };

    let result = if plain {
        run_plain(source)
    } else {
        run_screen(source, simulate)
    };

    // The source is gone, which tells the Bluetooth task to stop; give it a moment to disconnect cleanly.
    if !simulate {
        let_bluetooth_finish(&runtime);
    }
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("{error}");
            ExitCode::FAILURE
        }
    }
}

fn run_screen(mut source: Source, simulated: bool) -> io::Result<()> {
    let mut terminal = ratatui::try_init()?;
    let mut app = App::new(simulated, Instant::now());
    // When m was last seen. A held key arrives as a run of presses, and only the first
    // of them may turn the magnetometer over.
    let mut last_m: Option<Instant> = None;
    let result = (|| loop {
        let now = Instant::now();
        source.drain(|event| app.on_event(event, now));
        app.tick(now);
        terminal.draw(|frame| ui::draw(frame, &app))?;

        // Wait for a key for up to one frame (about 30 frames a second).
        if event::poll(Duration::from_millis(33))? {
            if let event::Event::Key(key) = event::read()? {
                if key.kind == KeyEventKind::Press {
                    match key.code {
                        KeyCode::Char('c') if key.modifiers.contains(KeyModifiers::CONTROL) => {
                            return Ok(())
                        }
                        KeyCode::Char('q') | KeyCode::Esc => return Ok(()),
                        KeyCode::Char('r') => app.recenter(Instant::now()),
                        KeyCode::Char('m') => {
                            let now = Instant::now();
                            let held = Duration::from_millis(600);
                            if last_m.is_none_or(|last| now.duration_since(last) > held) {
                                app.toggle_magnetometer(now);
                            }
                            last_m = Some(now);
                        }
                        _ => {}
                    }
                }
            }
        }
    })();
    ratatui::restore();
    result
}

fn run_plain(mut source: Source) -> io::Result<()> {
    let mut app = App::new(false, Instant::now());
    let mut out = io::stdout().lock();
    // Time of the newest activity line already printed.
    let mut noted = -1.0f32;
    loop {
        let now = Instant::now();
        source.drain(|event| app.on_event(event, now));
        app.tick(now);

        // New activity lines first, then the current readings.
        for (at, text) in app.log.iter().filter(|(at, _)| *at > noted) {
            writeln!(out, "[{at:7.1}s] {text}")?;
        }
        if let Some((at, _)) = app.log.back() {
            noted = noted.max(*at);
        }
        if let (Link::Connected(_), Some(packet)) = (&app.link, &app.last) {
            let e = app.orientation.euler();
            let touch = packet.touch.map_or("not touched".to_string(), |t| {
                format!("{:>3},{:<3}", t.x, t.y)
            });
            writeln!(
                out,
                "yaw {:>+5.0}°  pitch {:>+5.0}°  roll {:>+5.0}°   touch {touch:<11}   buttons {}",
                app::whole_degrees(e.yaw),
                app::whole_degrees(e.pitch),
                app::whole_degrees(e.roll),
                app::button_names(packet.buttons),
            )?;
        }
        out.flush()?;
        std::thread::sleep(Duration::from_millis(250));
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
