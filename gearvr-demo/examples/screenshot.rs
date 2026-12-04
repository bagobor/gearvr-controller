//! Renders the demo's full-screen view to an SVG image, for the README.
//!
//! ```text
//! cargo run -p gearvr-demo --example screenshot -- docs/terminal-demo.svg
//! ```
//!
//! The picture is the program's real output: the simulated controller is run for a few
//! seconds, one frame is drawn into an off-screen terminal, and every cell of that frame is
//! copied into the image with its colour. Braille dots and box lines are drawn as shapes, so
//! the picture does not depend on which fonts the viewer has.

// The view's own source files are compiled into this example; not all of them is used here.
#![allow(dead_code)]

#[path = "../src/app.rs"]
mod app;
#[path = "../src/ui.rs"]
mod ui;

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::process::ExitCode;
use std::time::{Duration, Instant};

use gearvr_controller::ble::Event;
use gearvr_controller::sim::Simulator;
use ratatui::backend::TestBackend;
use ratatui::buffer::Buffer;
use ratatui::style::{Color, Modifier};
use ratatui::Terminal;

/// Terminal size in characters.
const COLUMNS: u16 = 100;
const ROWS: u16 = 34;
/// Seconds of simulated time before the frame is taken: the finger is on the touchpad, the
/// touchpad is clicked, and the magnetometer has been holding the heading for a while.
const MOMENT: f64 = 17.27;

/// One character cell, in pixels. Twice as tall as wide, so braille dots land on a square grid.
const CELL_W: f64 = 9.0;
const CELL_H: f64 = 18.0;
/// Height of the window's title bar.
const BAR: f64 = 34.0;
/// Top-left corner of the character grid. The half pixel keeps one-pixel lines sharp.
const LEFT: f64 = 18.0;
const TOP: f64 = BAR + 12.5;
const WIDTH: f64 = 2.0 * LEFT + COLUMNS as f64 * CELL_W;
const HEIGHT: f64 = TOP + ROWS as f64 * CELL_H + 13.5;

// The terminal theme. The demo only uses named colours, which every terminal maps to its own.
const BACKGROUND: &str = "#171c28";
const TITLE_BAR: &str = "#1f2636";
const EDGE: &str = "#2e3750";
const FOREGROUND: &str = "#d5dbe8";
/// How much dimmed text is faded.
const DIM: &str = "0.55";

fn hex(color: Color) -> String {
    match color {
        Color::Black => "#10141d",
        Color::Red => "#e5606f",
        Color::Green => "#72d39a",
        Color::Yellow => "#f5c95f",
        Color::Blue => "#4f96e8",
        Color::Magenta => "#c586e0",
        Color::Cyan => "#5fc7d1",
        Color::Gray => "#aab3c5",
        Color::DarkGray => "#606b82",
        Color::LightRed => "#ff7b8a",
        Color::LightGreen => "#8fe07f",
        Color::LightYellow => "#ffe08a",
        Color::LightBlue => "#62b0ff",
        Color::LightMagenta => "#dba6f2",
        Color::LightCyan => "#8fe3ea",
        Color::White => "#f4f6fb",
        Color::Rgb(r, g, b) => return format!("#{r:02x}{g:02x}{b:02x}"),
        _ => FOREGROUND,
    }
    .to_string()
}

/// Everything drawn in one colour and weight.
#[derive(Default)]
struct Layer {
    /// Braille dots, as path data.
    dots: String,
    /// Box-drawing lines, as path data.
    lines: String,
    /// Centres of filled (●) and hollow (○) markers.
    discs: Vec<(f64, f64)>,
    rings: Vec<(f64, f64)>,
    /// Words: the centre of the first character, the baseline, and the text.
    words: Vec<(f64, f64, String)>,
}

/// A number as short as SVG allows: at most two decimals, no trailing zeros.
fn n(value: f64) -> String {
    let text = format!("{value:.2}");
    text.trim_end_matches('0').trim_end_matches('.').to_string()
}

/// The arms of a box-drawing character: up, right, down, left.
fn arms(symbol: char) -> Option<[bool; 4]> {
    Some(match symbol {
        '─' => [false, true, false, true],
        '│' => [true, false, true, false],
        '┌' | '╭' => [false, true, true, false],
        '┐' | '╮' => [false, false, true, true],
        '└' | '╰' => [true, true, false, false],
        '┘' | '╯' => [true, false, false, true],
        '├' => [true, true, true, false],
        '┤' => [true, false, true, true],
        '┬' => [false, true, true, true],
        '┴' => [true, true, false, true],
        '┼' => [true, true, true, true],
        _ => return None,
    })
}

fn escape(text: &str) -> String {
    text.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
}

fn svg(buffer: &Buffer, command: &str) -> String {
    // Keyed by colour, dimmed, bold.
    let mut layers: BTreeMap<(String, bool, bool), Layer> = BTreeMap::new();

    for row in 0..buffer.area.height {
        let top = TOP + row as f64 * CELL_H;
        // The word being collected: its layer, first column and text.
        let mut word: Option<((String, bool, bool), u16, String)> = None;
        let flush = |word: &mut Option<((String, bool, bool), u16, String)>,
                     layers: &mut BTreeMap<_, Layer>| {
            if let Some((key, column, text)) = word.take() {
                let x = LEFT + column as f64 * CELL_W + CELL_W / 2.0;
                layers
                    .entry(key)
                    .or_default()
                    .words
                    .push((x, top + 13.5, text));
            }
        };

        for column in 0..buffer.area.width {
            let cell = &buffer[(column, row)];
            let symbol = cell.symbol().chars().next().unwrap_or(' ');
            let key = (
                hex(cell.fg),
                cell.modifier.contains(Modifier::DIM),
                cell.modifier.contains(Modifier::BOLD),
            );
            let left = LEFT + column as f64 * CELL_W;
            let (cx, cy) = (left + CELL_W / 2.0, top + CELL_H / 2.0);

            let is_text = match symbol {
                ' ' | '\u{2800}' => false,
                '\u{2801}'..='\u{28ff}' => {
                    let bits = symbol as u32 - 0x2800;
                    // Bit for each dot: left column top to bottom, then right column.
                    let places = [[0x01, 0x02, 0x04, 0x40], [0x08, 0x10, 0x20, 0x80]];
                    let layer = layers.entry(key.clone()).or_default();
                    for (i, side) in places.iter().enumerate() {
                        for (j, bit) in side.iter().enumerate() {
                            if bits & bit != 0 {
                                let x = left + (i as f64 + 0.5) * CELL_W / 2.0;
                                let y = top + (j as f64 + 0.5) * CELL_H / 4.0;
                                // A tiny stroke with round ends draws a dot.
                                write!(layer.dots, "M{} {}h.01", n(x), n(y)).unwrap();
                            }
                        }
                    }
                    false
                }
                '●' => {
                    layers.entry(key.clone()).or_default().discs.push((cx, cy));
                    false
                }
                '○' => {
                    layers.entry(key.clone()).or_default().rings.push((cx, cy));
                    false
                }
                _ => match arms(symbol) {
                    Some(arms) => {
                        let ends = [
                            (cx, top),
                            (left + CELL_W, cy),
                            (cx, top + CELL_H),
                            (left, cy),
                        ];
                        let layer = layers.entry(key.clone()).or_default();
                        for (end, _) in ends.iter().zip(arms).filter(|(_, has)| *has) {
                            write!(
                                layer.lines,
                                "M{} {}L{} {}",
                                n(cx),
                                n(cy),
                                n(end.0),
                                n(end.1)
                            )
                            .unwrap();
                        }
                        false
                    }
                    None => true,
                },
            };

            if !is_text {
                flush(&mut word, &mut layers);
            } else if let Some((current, _, text)) = &mut word {
                if *current == key {
                    text.push(symbol);
                } else {
                    flush(&mut word, &mut layers);
                    word = Some((key, column, symbol.to_string()));
                }
            } else {
                word = Some((key, column, symbol.to_string()));
            }
        }
        flush(&mut word, &mut layers);
    }

    let mut out = String::new();
    let (w, h) = (n(WIDTH), n(HEIGHT));
    writeln!(
        out,
        r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" width="{w}" height="{h}" role="img" aria-labelledby="t">"#
    )
    .unwrap();
    writeln!(
        out,
        "<title id=\"t\">The gearvr-demo terminal view: a wireframe of the controller, the \
         touchpad, the buttons and three sensor traces, showing a simulated controller</title>"
    )
    .unwrap();
    // The window: body, title bar (square at the bottom, round at the top) and outline.
    writeln!(
        out,
        r#"<rect width="{w}" height="{h}" rx="10" fill="{BACKGROUND}"/>"#
    )
    .unwrap();
    writeln!(
        out,
        r#"<path d="M0 {bar}V10a10 10 0 0 1 10-10H{right}a10 10 0 0 1 10 10V{bar}z" fill="{TITLE_BAR}"/>"#,
        bar = n(BAR),
        right = n(WIDTH - 10.0),
    )
    .unwrap();
    writeln!(
        out,
        r#"<rect x=".5" y=".5" width="{}" height="{}" rx="9.5" fill="none" stroke="{EDGE}"/>"#,
        n(WIDTH - 1.0),
        n(HEIGHT - 1.0),
    )
    .unwrap();
    writeln!(
        out,
        r#"<g font-family="ui-monospace,SFMono-Regular,'SF Mono',Menlo,Consolas,'Liberation Mono','DejaVu Sans Mono',monospace" font-size="15" text-anchor="middle">"#
    )
    .unwrap();
    writeln!(
        out,
        r#"<text x="{}" y="{}" font-size="13" fill="{FOREGROUND}" fill-opacity="{DIM}">{}</text>"#,
        n(WIDTH / 2.0),
        n(BAR / 2.0 + 4.5),
        escape(command),
    )
    .unwrap();

    for ((color, dim, bold), layer) in &layers {
        let fade = if *dim {
            format!(r#" opacity="{DIM}""#)
        } else {
            String::new()
        };
        let weight = if *bold { r#" font-weight="700""# } else { "" };
        writeln!(out, r#"<g fill="{color}"{fade}{weight}>"#).unwrap();
        if !layer.dots.is_empty() {
            writeln!(
                out,
                r#"<path d="{}" fill="none" stroke="{color}" stroke-width="3.3" stroke-linecap="round"/>"#,
                layer.dots
            )
            .unwrap();
        }
        if !layer.lines.is_empty() {
            writeln!(
                out,
                r#"<path d="{}" fill="none" stroke="{color}"/>"#,
                layer.lines
            )
            .unwrap();
        }
        for (x, y) in &layer.discs {
            writeln!(out, r#"<circle cx="{}" cy="{}" r="3.8"/>"#, n(*x), n(*y)).unwrap();
        }
        for (x, y) in &layer.rings {
            writeln!(
                out,
                r#"<circle cx="{}" cy="{}" r="3.3" fill="none" stroke="{color}" stroke-width="1.2"/>"#,
                n(*x),
                n(*y)
            )
            .unwrap();
        }
        for (x, y, text) in &layer.words {
            // One position per character keeps the grid whatever font the viewer has.
            let places: Vec<String> = (0..text.chars().count())
                .map(|i| n(x + i as f64 * CELL_W))
                .collect();
            writeln!(
                out,
                r#"<text x="{}" y="{}">{}</text>"#,
                places.join(" "),
                n(*y),
                escape(text)
            )
            .unwrap();
        }
        writeln!(out, "</g>").unwrap();
    }
    writeln!(out, "</g>\n</svg>").unwrap();
    out
}

fn main() -> ExitCode {
    let mut args = std::env::args().skip(1);
    let Some(path) = args.next() else {
        eprintln!("Usage: screenshot <output.svg> [seconds of simulated time]");
        return ExitCode::from(2);
    };
    let moment = match args.next().map(|text| text.parse::<f64>()) {
        None => MOMENT,
        Some(Ok(seconds)) if seconds >= 0.0 => seconds,
        Some(_) => {
            eprintln!("The second argument is a number of seconds, for example 17.3.");
            return ExitCode::from(2);
        }
    };

    // The same steps `gearvr-demo --simulate` goes through, on a clock that runs instantly.
    let start = Instant::now();
    let mut app = app::App::new(true, start);
    let mut controller = app::simulator();
    app.on_event(
        Event::Connected {
            name: Simulator::NAME.into(),
            battery: None,
        },
        start,
    );
    while controller.elapsed() < moment {
        let now = start + Duration::from_secs_f64(controller.elapsed());
        app.on_event(Event::Packet(controller.next_packet()), now);
        app.tick(now);
    }

    let mut terminal =
        Terminal::new(TestBackend::new(COLUMNS, ROWS)).expect("an off-screen terminal");
    terminal
        .draw(|frame| ui::draw(frame, &app))
        .expect("drawing off screen cannot fail");
    let image = svg(
        terminal.backend().buffer(),
        "cargo run -p gearvr-demo -- --simulate",
    );

    if let Some(folder) = std::path::Path::new(&path).parent() {
        if let Err(error) = std::fs::create_dir_all(folder) {
            eprintln!("Could not create {}: {error}", folder.display());
            return ExitCode::FAILURE;
        }
    }
    match std::fs::write(&path, &image) {
        Ok(()) => {
            println!("Wrote {path} ({} bytes)", image.len());
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("Could not write {path}: {error}");
            ExitCode::FAILURE
        }
    }
}
