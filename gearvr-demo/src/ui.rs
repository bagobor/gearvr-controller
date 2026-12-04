//! Draws the full-screen view.

use std::collections::VecDeque;

use gearvr_controller::{Buttons, Touch};
use ratatui::layout::{Alignment, Constraint, Layout, Rect};
use ratatui::style::{Color, Modifier, Style};
use ratatui::symbols::Marker;
use ratatui::text::{Line, Span};
use ratatui::widgets::canvas::{Canvas, Circle, Context, Line as Segment, Points};
use ratatui::widgets::{Axis, Block, Chart, Dataset, GraphType, Paragraph};
use ratatui::Frame;

use crate::app::{App, Link, HISTORY};

/// Colours for the x, y and z axes. Named colours follow the terminal's own theme.
const AXIS: [Color; 3] = [Color::LightRed, Color::LightGreen, Color::LightBlue];
/// Anything pressed or touched.
const ACTIVE: Color = Color::Yellow;

pub fn draw(frame: &mut Frame, app: &App) {
    let [header, top, traces, log, footer] = Layout::vertical([
        Constraint::Length(1),
        Constraint::Fill(3),
        Constraint::Fill(2),
        Constraint::Length(5),
        Constraint::Length(1),
    ])
    .areas(frame.area());

    draw_header(frame, header, app);

    let [model, pad, buttons] = Layout::horizontal([
        Constraint::Fill(1),
        Constraint::Length(24),
        Constraint::Length(20),
    ])
    .areas(top);
    draw_model(frame, model, app);
    draw_touchpad(frame, pad, app);
    draw_buttons(frame, buttons, app);

    let [accel, gyro, mag] = Layout::horizontal([Constraint::Fill(1); 3]).areas(traces);
    draw_trace(frame, accel, "Acceleration m/s²", &app.accel, 12.0);
    draw_trace(frame, gyro, "Rotation rad/s", &app.gyro, 2.0);
    draw_trace(frame, mag, "Magnetic field µT", &app.magnetic_field(), 50.0);

    draw_log(frame, log, app);
    draw_footer(frame, footer, app);
}

fn draw_header(frame: &mut Frame, area: Rect, app: &App) {
    let status = match &app.link {
        Link::Connected(name) => Span::styled(format!(" ● Connected to {name}"), Color::Green),
        Link::Searching => Span::styled(" ○ Searching for a Gear VR Controller", Color::Yellow),
    };
    let status_width = status.content.chars().count();

    let mut facts = Vec::new();
    if let (Link::Connected(_), Some(packet)) = (&app.link, &app.last) {
        if let Some(battery) = app.battery {
            facts.push(format!("battery {battery}%"));
        }
        facts.push(format!("{} °C", packet.temperature));
        facts.push(format!("{:.0} packets/s", app.rate));
        facts.push(app.heading_status());
    }
    // On a narrow screen the status wins: drop facts, least important first, until the rest fits.
    let width_of = |facts: &[String]| facts.iter().map(|f| f.chars().count() + 4).sum::<usize>();
    while !facts.is_empty() && status_width + 2 + width_of(&facts) > area.width as usize {
        facts.remove(0);
    }
    let right = format!("{} ", facts.join("    "));

    let [left_area, right_area] = Layout::horizontal([
        Constraint::Fill(1),
        Constraint::Length(right.chars().count() as u16),
    ])
    .areas(area);
    frame.render_widget(Paragraph::new(status), left_area);
    frame.render_widget(
        Paragraph::new(right).alignment(Alignment::Right),
        right_area,
    );
}

/// Canvas bounds that show a square region of half-size `radius` without stretching it.
/// A terminal cell is about twice as tall as wide and holds 2×4 braille dots, so dots are square.
fn square_bounds(area: Rect, radius: f64) -> ([f64; 2], [f64; 2]) {
    let (w, h) = (
        area.width.max(1) as f64 * 2.0,
        area.height.max(1) as f64 * 4.0,
    );
    let (x, y) = if w > h {
        (radius * w / h, radius)
    } else {
        (radius, radius * h / w)
    };
    ([-x, x], [-y, y])
}

// The controller's shape, in centimetres, in its own frame: x right, y toward the tip, z up.

/// Cross-sections from the end of the handle to the nose: (y, half width, top, bottom).
const SECTIONS: [(f32, f32, f32, f32); 5] = [
    (-5.6, 1.2, 0.3, -1.5),
    (-1.0, 1.5, 0.6, -1.2),
    (1.2, 1.9, 0.7, -0.7),
    (4.6, 1.9, 0.7, -0.5),
    (5.6, 1.1, 0.5, -0.2),
];
const PAD_CENTRE: [f32; 3] = [0.0, 2.9, 0.72];
const PAD_RADIUS: f32 = 1.45;
const NOSE: [f32; 3] = [0.0, 5.6, 0.15];
const RAY_LENGTH: f32 = 8.0;

type Edge = ([f32; 3], [f32; 3]);

fn ring(centre: [f32; 3], radius: f32, steps: usize) -> Vec<Edge> {
    let point = |i: usize| {
        let a = i as f32 / steps as f32 * std::f32::consts::TAU;
        [
            centre[0] + radius * a.cos(),
            centre[1] + radius * a.sin(),
            centre[2],
        ]
    };
    (0..steps).map(|i| (point(i), point(i + 1))).collect()
}

fn body_edges() -> Vec<Edge> {
    let corners = |(y, hw, top, bottom): (f32, f32, f32, f32)| {
        [
            [-hw, y, top],
            [hw, y, top],
            [hw, y, bottom],
            [-hw, y, bottom],
        ]
    };
    let mut edges = Vec::new();
    for (i, section) in SECTIONS.iter().enumerate() {
        let c = corners(*section);
        for k in 0..4 {
            // Outlines at the tail, where the head begins, and at the nose keep the drawing readable.
            if i % 2 == 0 {
                edges.push((c[k], c[(k + 1) % 4]));
            }
            if let Some(next) = SECTIONS.get(i + 1) {
                edges.push((c[k], corners(*next)[k]));
            }
        }
    }
    // Trigger, under the head.
    for x in [-0.5, 0.5] {
        edges.push(([x, 1.6, -0.75], [x, 2.6, -1.8]));
        edges.push(([x, 2.6, -1.8], [x, 3.8, -0.6]));
    }
    edges.push(([-0.5, 2.6, -1.8], [0.5, 2.6, -1.8]));
    // Back and Home, behind the touchpad.
    for y in [0.5, -0.4] {
        edges.push(([-0.35, y, 0.63], [0.35, y, 0.63]));
    }
    edges
}

/// Draws the controller as seen from behind and above, so pointing it away from you points up the screen.
fn draw_model(frame: &mut Frame, area: Rect, app: &App) {
    let block = Block::bordered().title(" Orientation ");
    let inner = block.inner(area);
    frame.render_widget(block, area);
    let [canvas_area, readout] =
        Layout::vertical([Constraint::Fill(1), Constraint::Length(1)]).areas(inner);

    let q = app.orientation.quaternion();
    let buttons = app.last.map_or(Buttons::NONE, |p| p.buttons);
    let touch = app.last.and_then(|p| p.touch);

    let (tilt_sin, tilt_cos) = 35f32.to_radians().sin_cos();
    let project = move |p: [f32; 3]| {
        let w = q.rotate(p);
        let up = w[2] * tilt_cos + w[1] * tilt_sin;
        let depth = w[1] * tilt_cos - w[2] * tilt_sin;
        let scale = 45.0 / (45.0 + depth);
        ((w[0] * scale) as f64, (up * scale) as f64)
    };
    let stroke = move |ctx: &mut Context, edges: &[Edge], color: Color| {
        for (a, b) in edges {
            let ((x1, y1), (x2, y2)) = (project(*a), project(*b));
            ctx.draw(&Segment::new(x1, y1, x2, y2, color));
        }
    };

    let (x_bounds, y_bounds) = square_bounds(canvas_area, 7.0);
    let canvas = Canvas::default()
        .marker(Marker::Braille)
        .x_bounds(x_bounds)
        .y_bounds(y_bounds)
        .paint(move |ctx| {
            // Pointer: a dashed ray out of the nose, solid and lit while the trigger is held.
            let along = |d: f32| [NOSE[0], NOSE[1] + d, NOSE[2]];
            let ray: Vec<Edge> = if buttons.trigger() {
                vec![(along(0.0), along(RAY_LENGTH))]
            } else {
                (0..8)
                    .map(|i| i as f32 * RAY_LENGTH / 8.0)
                    .map(|d| (along(d), along(d + RAY_LENGTH / 16.0)))
                    .collect()
            };
            stroke(
                ctx,
                &ray,
                if buttons.trigger() {
                    ACTIVE
                } else {
                    Color::DarkGray
                },
            );

            ctx.layer();
            stroke(ctx, &body_edges(), Color::Reset);
            stroke(
                ctx,
                &ring(PAD_CENTRE, PAD_RADIUS, 20),
                if buttons.touchpad() {
                    ACTIVE
                } else {
                    Color::Reset
                },
            );

            if let Some(touch) = touch {
                let (nx, ny) = touch.normalized();
                let finger = [
                    PAD_CENTRE[0] + nx * PAD_RADIUS,
                    PAD_CENTRE[1] + ny * PAD_RADIUS,
                    PAD_CENTRE[2],
                ];
                ctx.layer();
                stroke(ctx, &ring(finger, 0.3, 6), ACTIVE);
            }
        });
    frame.render_widget(canvas, canvas_area);

    let e = app.orientation.euler();
    let angle = |label: &'static str, radians: f32| {
        [
            Span::styled(label, Modifier::DIM),
            Span::raw(format!("{:>+4.0}° ", crate::app::whole_degrees(radians))),
        ]
    };
    let spans: Vec<Span> = [
        angle(" yaw ", e.yaw),
        angle("pitch ", e.pitch),
        angle("roll ", e.roll),
    ]
    .into_iter()
    .flatten()
    .collect();
    frame.render_widget(Paragraph::new(Line::from(spans)), readout);
}

fn draw_touchpad(frame: &mut Frame, area: Rect, app: &App) {
    let block = Block::bordered().title(" Touchpad ");
    let inner = block.inner(area);
    frame.render_widget(block, area);
    let [canvas_area, readout] =
        Layout::vertical([Constraint::Fill(1), Constraint::Length(1)]).areas(inner);

    let touch: Option<Touch> = app.last.and_then(|p| p.touch);
    let clicked = app.last.is_some_and(|p| p.buttons.touchpad());
    let (x_bounds, y_bounds) = square_bounds(canvas_area, 1.1);
    let canvas = Canvas::default()
        .marker(Marker::Braille)
        .x_bounds(x_bounds)
        .y_bounds(y_bounds)
        .paint(move |ctx| {
            ctx.draw(&Circle::new(
                0.0,
                0.0,
                1.0,
                if clicked { ACTIVE } else { Color::Reset },
            ));
            if let Some(touch) = touch {
                let (x, y) = touch.normalized();
                let (x, y) = (x as f64, y as f64);
                ctx.layer();
                ctx.draw(&Circle::new(x, y, 0.1, ACTIVE));
                ctx.draw(&Points::new(&[(x, y)], ACTIVE));
            }
        });
    frame.render_widget(canvas, canvas_area);

    let text = match touch {
        Some(t) => Line::from(vec![
            Span::styled(" x ", Modifier::DIM),
            Span::raw(format!("{:<5}", t.x)),
            Span::styled("y ", Modifier::DIM),
            Span::raw(t.y.to_string()),
        ]),
        None => Line::styled(" not touched", Modifier::DIM),
    };
    frame.render_widget(Paragraph::new(text), readout);
}

fn draw_buttons(frame: &mut Frame, area: Rect, app: &App) {
    let held = app.last.map_or(Buttons::NONE, |p| p.buttons);
    let lines: Vec<Line> = Buttons::ALL
        .iter()
        .map(|(button, name)| {
            if held.contains(*button) {
                Line::styled(format!(" ● {name}"), Style::new().fg(ACTIVE).bold())
            } else {
                Line::styled(format!(" ○ {name}"), Modifier::DIM)
            }
        })
        .collect();
    frame.render_widget(
        Paragraph::new(lines).block(Block::bordered().title(" Buttons ")),
        area,
    );
}

/// Rounds up to 1, 2 or 5 times a power of ten, so the axis ends on a readable number.
fn round_up(value: f32) -> f32 {
    let magnitude = 10f32.powf(value.log10().floor());
    let steps = [1.0, 2.0, 5.0, 10.0];
    steps
        .iter()
        .map(|s| s * magnitude)
        .find(|limit| *limit >= value)
        .unwrap_or(10.0 * magnitude)
}

fn draw_trace(
    frame: &mut Frame,
    area: Rect,
    title: &str,
    history: &VecDeque<[f32; 3]>,
    least: f32,
) {
    let series: [Vec<(f64, f64)>; 3] = std::array::from_fn(|k| {
        history
            .iter()
            .enumerate()
            .map(|(i, v)| (i as f64, v[k] as f64))
            .collect()
    });
    let peak = history
        .iter()
        .flatten()
        .fold(least, |peak, v| peak.max(v.abs()));
    let limit = round_up(peak) as f64;

    let title = Line::from(vec![
        Span::raw(format!(" {title}  ")),
        Span::styled("x ", AXIS[0]),
        Span::styled("y ", AXIS[1]),
        Span::styled("z ", AXIS[2]),
    ]);
    let datasets = series
        .iter()
        .zip(AXIS)
        .map(|(data, color)| {
            Dataset::default()
                .marker(Marker::Braille)
                .graph_type(GraphType::Line)
                .style(color)
                .data(data)
        })
        .collect();
    let chart = Chart::new(datasets)
        .block(Block::bordered().title(title))
        .legend_position(None)
        .x_axis(Axis::default().bounds([0.0, (HISTORY - 1) as f64]))
        .y_axis(
            Axis::default()
                .bounds([-limit, limit])
                .labels([
                    format!("{:.0}", -limit),
                    "0".to_string(),
                    format!("{limit:.0}"),
                ])
                .style(Modifier::DIM),
        );
    frame.render_widget(chart, area);
}

fn draw_log(frame: &mut Frame, area: Rect, app: &App) {
    let block = Block::bordered().title(" Activity ");
    let rows = block.inner(area).height as usize;
    let lines: Vec<Line> = app
        .log
        .iter()
        .skip(app.log.len().saturating_sub(rows))
        .map(|(at, text)| {
            Line::from(vec![
                Span::styled(format!(" {at:>6.1}s  "), Modifier::DIM),
                Span::raw(text.as_str()),
            ])
        })
        .collect();
    frame.render_widget(Paragraph::new(lines).block(block), area);
}

fn draw_footer(frame: &mut Frame, area: Rect, app: &App) {
    let key = |k: &'static str| Span::styled(k, Modifier::BOLD);
    let mut spans = vec![
        Span::raw(" "),
        key("q"),
        Span::raw(" quit    "),
        key("r"),
        Span::raw(" recenter (or press Home)    "),
        key("m"),
        Span::raw(" magnetometer"),
    ];
    if app.simulated {
        spans.push(Span::styled("    simulated data", ACTIVE));
    }
    frame.render_widget(Paragraph::new(Line::from(spans)), area);
}

#[cfg(test)]
mod tests {
    use super::*;
    use gearvr_controller::ble::Event;
    use gearvr_controller::sim::Simulator;
    use ratatui::backend::TestBackend;
    use ratatui::Terminal;
    use std::time::{Duration, Instant};

    /// Runs the simulated controller for `seconds` and renders one frame.
    fn render(seconds: f64, width: u16, height: u16) -> String {
        let start = Instant::now();
        let mut app = App::new(true, start);
        let mut sim = crate::app::simulator();
        app.on_event(
            Event::Connected {
                name: Simulator::NAME.into(),
                battery: Some(80),
            },
            start,
        );
        while sim.elapsed() < seconds {
            let now = start + Duration::from_secs_f64(sim.elapsed());
            app.on_event(Event::Packet(sim.next_packet()), now);
            app.tick(now);
        }
        let mut terminal = Terminal::new(TestBackend::new(width, height)).unwrap();
        terminal.draw(|frame| draw(frame, &app)).unwrap();
        terminal.backend().to_string()
    }

    #[test]
    fn shows_the_controller_state() {
        // 7.2 s into the script the trigger is held and the finger has left the pad.
        let screen = render(7.2, 110, 34);
        println!("{screen}");
        for expected in [
            "Connected to Simulated controller",
            "battery 80%",
            "25 °C",
            "69 packets/s",
            "heading held",
            "m magnetometer",
            "● Trigger",
            "○ Back",
            "not touched",
            "yaw",
            "Touchpad click pressed",
            "simulated data",
        ] {
            assert!(screen.contains(expected), "missing {expected:?}");
        }
        assert!(
            screen
                .chars()
                .any(|c| ('\u{2801}'..='\u{28ff}').contains(&c)),
            "nothing drawn in braille"
        );
    }

    #[test]
    fn shows_the_touch_position() {
        // A standard 80×24 terminal.
        let screen = render(3.0, 80, 24);
        println!("{screen}");
        assert!(screen.contains(" x ") && !screen.contains("not touched"));
    }

    #[test]
    fn survives_tiny_and_empty_screens() {
        for (w, h) in [(80, 24), (40, 12), (10, 4), (1, 1)] {
            render(1.0, w, h);
        }
        // Nothing received yet.
        let app = App::new(false, Instant::now());
        let mut terminal = Terminal::new(TestBackend::new(80, 24)).unwrap();
        terminal.draw(|frame| draw(frame, &app)).unwrap();
        assert!(terminal
            .backend()
            .to_string()
            .contains("Searching for a Gear VR Controller"));
    }

    #[test]
    fn axis_limits_are_round_numbers() {
        assert_eq!(round_up(12.0), 20.0);
        assert_eq!(round_up(2.0), 2.0);
        assert_eq!(round_up(307.0), 500.0);
        assert_eq!(round_up(0.3), 0.5);
    }

    #[test]
    fn the_model_keeps_its_proportions() {
        let (x, y) = square_bounds(Rect::new(0, 0, 60, 15), 10.0);
        // 120 dots wide by 60 tall: the horizontal range must be twice the vertical one.
        assert_eq!((x, y), ([-20.0, 20.0], [-10.0, 10.0]));
    }
}
