//! What the demo knows about the controller, independent of how it is shown.

use std::collections::VecDeque;
use std::time::{Duration, Instant};

use gearvr_controller::ble::Event;
use gearvr_controller::{Buttons, Orientation, Packet};

/// Packets kept for the sensor traces (about four seconds).
pub const HISTORY: usize = 280;
const LOG_LINES: usize = 50;

pub enum Link {
    Searching,
    Connected(String),
}

pub struct App {
    pub link: Link,
    pub simulated: bool,
    pub battery: Option<u8>,
    pub orientation: Orientation,
    /// The most recent packet since connecting.
    pub last: Option<Packet>,
    pub accel: VecDeque<[f32; 3]>,
    pub gyro: VecDeque<[f32; 3]>,
    pub mag: VecDeque<[f32; 3]>,
    /// Packets received per second, measured over the last second.
    pub rate: f32,
    /// Seconds since start and what happened, oldest first.
    pub log: VecDeque<(f32, String)>,
    started: Instant,
    window_start: Instant,
    window_packets: u32,
}

impl App {
    pub fn new(simulated: bool, now: Instant) -> App {
        App {
            link: Link::Searching,
            simulated,
            battery: None,
            orientation: Orientation::new(),
            last: None,
            accel: VecDeque::with_capacity(HISTORY),
            gyro: VecDeque::with_capacity(HISTORY),
            mag: VecDeque::with_capacity(HISTORY),
            rate: 0.0,
            log: VecDeque::new(),
            started: now,
            window_start: now,
            window_packets: 0,
        }
    }

    pub fn on_event(&mut self, event: Event, now: Instant) {
        match event {
            Event::Searching => {
                self.link = Link::Searching;
                self.note(
                    now,
                    "Searching for a controller. Press a button on it to wake it.",
                );
            }
            Event::Connected { name, battery } => {
                self.note(now, format!("Connected to {name}"));
                self.link = Link::Connected(name);
                self.battery = battery;
                self.orientation.reset();
                self.last = None;
            }
            Event::Packet(packet) => self.on_packet(packet, now),
            Event::Disconnected => {
                self.link = Link::Searching;
                self.last = None;
                self.note(
                    now,
                    "Controller disconnected. It sleeps when left still for about a minute.",
                );
            }
            Event::Error(message) => self.note(now, message),
        }
    }

    fn on_packet(&mut self, packet: Packet, now: Instant) {
        self.orientation.update(&packet);

        let before = self.last.map_or(Buttons::NONE, |p| p.buttons);
        let pressed = packet.buttons.pressed_since(before);
        for (button, name) in Buttons::ALL {
            if pressed.contains(button) {
                if button == Buttons::HOME {
                    self.orientation.recenter();
                    self.note(now, "Home pressed: heading recentered");
                } else {
                    self.note(now, format!("{name} pressed"));
                }
            }
        }

        let newest = packet.samples[2];
        for (trace, value) in [
            (&mut self.accel, newest.accel),
            (&mut self.gyro, newest.gyro),
            (&mut self.mag, packet.mag),
        ] {
            if trace.len() == HISTORY {
                trace.pop_front();
            }
            trace.push_back(value);
        }

        self.last = Some(packet);
        self.window_packets += 1;
    }

    /// Call regularly so the packet rate stays current, including when no data arrives.
    pub fn tick(&mut self, now: Instant) {
        let window = now.duration_since(self.window_start);
        if window >= Duration::from_secs(1) {
            self.rate = self.window_packets as f32 / window.as_secs_f32();
            self.window_packets = 0;
            self.window_start = now;
        }
    }

    pub fn recenter(&mut self, now: Instant) {
        self.orientation.recenter();
        self.note(now, "Heading recentered");
    }

    fn note(&mut self, now: Instant, text: impl Into<String>) {
        if self.log.len() == LOG_LINES {
            self.log.pop_front();
        }
        // Device names and error text end up here and are printed as they are, so nothing
        // that could steer the terminal (escape sequences, line breaks) may get through.
        let text: String = text.into().chars().filter(|c| !c.is_control()).collect();
        self.log
            .push_back((now.duration_since(self.started).as_secs_f32(), text));
    }
}

/// The names of the held buttons, for text output.
pub fn button_names(buttons: Buttons) -> String {
    let names: Vec<&str> = Buttons::ALL
        .iter()
        .filter(|(b, _)| buttons.contains(*b))
        .map(|(_, name)| *name)
        .collect();
    if names.is_empty() {
        "none".into()
    } else {
        names.join(", ")
    }
}

/// An angle in whole degrees. Adding zero turns a rounded "-0" into "0" so it never prints as "-0°".
pub fn whole_degrees(radians: f32) -> f32 {
    radians.to_degrees().round() + 0.0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn activity_lines_never_contain_control_characters() {
        let now = Instant::now();
        let mut app = App::new(false, now);
        app.on_event(
            Event::Connected {
                name: "Gear VR\x1b[2J Controller\r\n(AB12)".into(),
                battery: None,
            },
            now,
        );
        app.on_event(Event::Error("adapter\x1b]0;gone\x07 away".into()), now);
        let lines: Vec<&str> = app.log.iter().map(|(_, text)| text.as_str()).collect();
        assert_eq!(
            lines,
            [
                "Connected to Gear VR[2J Controller(AB12)",
                "adapter]0;gone away"
            ]
        );
    }
}
