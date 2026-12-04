//! What the viewer shows and how the controller changes it. Nothing here touches the GPU:
//! the scene turns controller events into a list of triangles, which is what gets tested.
//!
//! The controller sits at the centre of a dome and points at it. Holding the trigger paints
//! on the dome where the pointer lands.

use std::collections::VecDeque;
use std::f32::consts::TAU;

use gearvr_controller::{Buttons, Event, Orientation, Packet};

use crate::mesh::{
    add, cross, dot, look_at, multiply, normalize, perspective, rgb, scale, sub, Mat4, Mesh, Paint,
    Rung, V3,
};

/// Distance from the controller to the surface it paints on. Lengths are roughly centimetres.
pub const DOME_RADIUS: f32 = 60.0;

/// Brush colours, in the order the touchpad click steps through them.
pub const BRUSHES: [(&str, u32); 5] = [
    ("yellow", 0xf5c95f),
    ("red", 0xff7b8a),
    ("green", 0x8fe07f),
    ("blue", 0x62b0ff),
    ("white", 0xd5dbe8),
];
/// Brush widths, in the order the volume buttons step through them.
pub const SIZES: [f32; 5] = [0.4, 0.7, 1.1, 1.7, 2.6];
const DEFAULT_SIZE: usize = 2;

/// How long Back must be held to wipe the drawing, in seconds. Long enough that a brush
/// against the button does not cost you the picture.
pub const CLEAR_HOLD: f32 = 0.7;
/// How long the fading tail behind the pointer lasts, in seconds.
const TRAIL_SECONDS: f32 = 1.2;
/// The pointer must move this far (on a sphere of radius 1) before a stroke gets a new point.
const MIN_STEP: f32 = 0.004;
/// Points kept across all strokes. The oldest strokes go first.
pub const MAX_POINTS: usize = 12_000;

pub const BACKGROUND: u32 = 0x171c28;
const GRID: u32 = 0x2e3750;
const GRID_MAJOR: u32 = 0x4c5a82;
const BODY: u32 = 0x5b6889;
const PAD: u32 = 0x1c2230;
const KEY: u32 = 0x7483a8;
const TRIGGER: u32 = 0x3d4760;
const ACTIVE: u32 = 0xf5c95f;

/// Cross-sections from the end of the handle to the nose: (y, half width, top, bottom).
/// The same shape the terminal demo draws.
const SECTIONS: [(f32, f32, f32, f32); 5] = [
    (-5.6, 1.2, 0.3, -1.5),
    (-1.0, 1.5, 0.6, -1.2),
    (1.2, 1.9, 0.7, -0.7),
    (4.6, 1.9, 0.7, -0.5),
    (5.6, 1.1, 0.5, -0.2),
];
const PAD_CENTRE: V3 = [0.0, 2.9, 0.72];
const PAD_RADIUS: f32 = 1.45;
/// Where the pointer leaves the controller.
const NOSE: V3 = [0.0, 5.6, 0.15];
/// Points around each cross-section of the body.
const AROUND: usize = 16;

/// The fixed viewpoint: behind and above the controller, like looking over your own hand.
pub struct Camera {
    pub eye: V3,
    pub target: V3,
    /// Vertical field of view, in radians.
    pub fov_y: f32,
}

pub const CAMERA: Camera = Camera {
    eye: [0.0, -29.0, 13.0],
    target: [0.0, 30.0, 6.5],
    fov_y: 1.04,
};

impl Camera {
    /// Turns world positions into screen positions for a picture `aspect` times wider than tall.
    pub fn view_projection(&self, aspect: f32) -> Mat4 {
        multiply(
            &perspective(self.fov_y, aspect, 1.0, 400.0),
            &look_at(self.eye, self.target, [0.0, 0.0, 1.0]),
        )
    }

    /// Unit vectors pointing into the picture, to its right, and up it.
    fn axes(&self) -> (V3, V3, V3) {
        let forward = normalize(sub(self.target, self.eye)).unwrap_or([0.0, 1.0, 0.0]);
        let side = normalize(cross(forward, [0.0, 0.0, 1.0])).unwrap_or([1.0, 0.0, 0.0]);
        (forward, side, cross(side, forward))
    }
}

pub enum Link {
    Searching,
    Connected(String),
}

/// Where the controller points.
#[derive(Clone, Copy, Debug)]
pub struct Pointer {
    /// The tip of the controller.
    pub origin: V3,
    /// Unit vector from the centre of the dome to the spot the pointer lands on.
    pub hit: V3,
}

struct Stroke {
    brush: usize,
    width: f32,
    /// Unit vectors from the centre of the dome.
    points: Vec<V3>,
}

/// The triangles for one picture.
#[derive(Default)]
pub struct Frame {
    pub mesh: Mesh,
    /// The first this-many vertices are the backdrop: drawn first, in order, each over the
    /// last. The rest are solid objects in front of it, which hide one another by depth.
    pub backdrop: usize,
}

pub struct Scene {
    pub link: Link,
    pub battery: Option<u8>,
    /// The most recent problem reported by the Bluetooth connection.
    pub trouble: Option<String>,
    orientation: Orientation,
    last: Option<Packet>,
    strokes: Vec<Stroke>,
    /// True while the newest stroke is still being drawn.
    drawing: bool,
    /// Recent pointer positions with the time each was seen.
    trail: VecDeque<(f32, V3)>,
    brush: usize,
    size: usize,
    /// When the current press of Back began.
    back_since: Option<f32>,
    dome: Mesh,
}

impl Default for Scene {
    fn default() -> Scene {
        Scene::new()
    }
}

impl Scene {
    pub fn new() -> Scene {
        // The magnetometer keeps the heading, and with it the drawing, from drifting.
        let mut orientation = Orientation::new();
        orientation.use_magnetometer(true);
        Scene {
            link: Link::Searching,
            battery: None,
            trouble: None,
            orientation,
            last: None,
            strokes: Vec::new(),
            drawing: false,
            trail: VecDeque::new(),
            brush: 0,
            size: DEFAULT_SIZE,
            back_since: None,
            dome: dome(),
        }
    }

    /// Takes in one event. `now` is the time in seconds on any steadily running clock.
    pub fn on_event(&mut self, event: Event, now: f32) {
        match event {
            Event::Searching => self.link = Link::Searching,
            Event::Connected { name, battery } => {
                self.link = Link::Connected(name);
                self.battery = battery;
                self.trouble = None;
                self.orientation.reset();
                self.lift();
            }
            Event::Packet(packet) => self.on_packet(packet, now),
            Event::Disconnected => {
                self.link = Link::Searching;
                self.lift();
            }
            Event::Error(message) => self.trouble = Some(message),
        }
    }

    /// Forgets the controller's momentary state, as when it goes away.
    fn lift(&mut self) {
        self.last = None;
        self.drawing = false;
        self.back_since = None;
        self.trail.clear();
    }

    fn on_packet(&mut self, packet: Packet, now: f32) {
        self.orientation.update(&packet);

        let before = self.last.map_or(Buttons::NONE, |p| p.buttons);
        let pressed = packet.buttons.pressed_since(before);
        if pressed.home() {
            self.recenter();
        }
        if pressed.touchpad() {
            self.brush = (self.brush + 1) % BRUSHES.len();
            self.drawing = false;
        }
        if pressed.volume_up() {
            self.size = (self.size + 1).min(SIZES.len() - 1);
            self.drawing = false;
        }
        if pressed.volume_down() {
            self.size = self.size.saturating_sub(1);
            self.drawing = false;
        }
        if packet.buttons.back() {
            let since = *self.back_since.get_or_insert(now);
            if now - since >= CLEAR_HOLD {
                self.clear();
            }
        } else {
            self.back_since = None;
        }

        self.last = Some(packet);
        let Some(pointer) = self.pointer() else {
            return;
        };
        self.trail.push_back((now, pointer.hit));
        while self
            .trail
            .front()
            .is_some_and(|(seen, _)| now - seen > TRAIL_SECONDS)
        {
            self.trail.pop_front();
        }
        if packet.buttons.trigger() {
            self.paint(pointer.hit);
        } else {
            self.drawing = false;
        }
    }

    /// Puts the brush down at `hit`, or moves it there if it is already down.
    fn paint(&mut self, hit: V3) {
        if !self.drawing {
            self.strokes.push(Stroke {
                brush: self.brush,
                width: SIZES[self.size],
                points: vec![hit],
            });
            self.drawing = true;
        } else if let Some(stroke) = self.strokes.last_mut() {
            let moved = stroke
                .points
                .last()
                .is_none_or(|last| dot(sub(hit, *last), sub(hit, *last)) > MIN_STEP * MIN_STEP);
            if moved {
                stroke.points.push(hit);
            }
        }
        while self.point_count() > MAX_POINTS {
            if self.strokes.len() > 1 {
                self.strokes.remove(0);
            } else {
                // One endless stroke: let go of its beginning.
                let stroke = &mut self.strokes[0];
                let extra = stroke.points.len() - MAX_POINTS;
                stroke.points.drain(..extra);
            }
        }
    }

    /// Makes the direction the controller points the new "straight ahead".
    pub fn recenter(&mut self) {
        self.orientation.recenter();
        // The pointer jumps, so a stroke in progress must not follow it.
        self.drawing = false;
        self.trail.clear();
    }

    /// Turns holding the heading with the magnetometer off, or back on.
    pub fn toggle_magnetometer(&mut self) {
        let on = self.orientation.mag_calibrator().is_none();
        self.orientation.use_magnetometer(on);
    }

    /// What the magnetometer is doing for the heading, in a few words.
    fn heading_status(&self) -> String {
        let Some(calibrator) = self.orientation.mag_calibrator() else {
            return "magnetometer off".into();
        };
        if self.orientation.heading_held() {
            "heading held".into()
        } else if let Some(calibration) = calibrator.calibration() {
            let fits = |packet: &Packet| calibration.fits(packet.mag);
            if self.last.as_ref().is_some_and(|packet| !fits(packet)) {
                // The offset is known but this reading has the wrong strength.
                "magnet nearby".into()
            } else {
                // Just connected, or the field here is too steep to tell the heading by.
                "finding heading".into()
            }
        } else if calibrator.progress() < 1.0 {
            // In steps of ten, so the status line is not rewritten all the time.
            let tenths = (calibrator.progress() * 10.0).floor() as u32;
            format!("learning compass {}%", tenths * 10)
        } else {
            "compass does not fit".into()
        }
    }

    /// One line of numbers for a log: where the controller points, the magnetometer's
    /// latest reading, and what has been worked out about the magnetometer.
    // Only the desktop app keeps a log.
    #[cfg_attr(target_arch = "wasm32", allow(dead_code))]
    pub fn diagnostics(&self) -> String {
        let Some(packet) = &self.last else {
            return "no data".into();
        };
        let angles = self.orientation.euler();
        let bias = match self.orientation.gyro_bias() {
            Some(bias) => {
                let [x, y, z] = bias.map(f32::to_degrees);
                format!("gyro bias ({x:.1}, {y:.1}, {z:.1}) deg/s")
            }
            None => "gyro bias unknown".into(),
        };
        let [x, y, z] = packet.mag;
        let mut line = format!(
            "yaw {:.0} pitch {:.0} roll {:.0} deg | {bias} | reading ({x:.0}, {y:.0}, {z:.0}) uT \
             | {}",
            angles.yaw.to_degrees(),
            angles.pitch.to_degrees(),
            angles.roll.to_degrees(),
            self.heading_status()
        );
        let Some(calibrator) = self.orientation.mag_calibrator() else {
            return line;
        };
        match calibrator.estimate() {
            Some(fit) => {
                let [x, y, z] = fit.offset;
                line += &format!(
                    " | best fit: offset ({x:.0}, {y:.0}, {z:.0}) uT, field {:.0} uT, \
                     turning {:.2}, spread {:.3}, mismatch {:.3}, {}",
                    fit.field,
                    fit.turning,
                    fit.spread,
                    fit.mismatch,
                    if fit.trusted() {
                        "trusted"
                    } else {
                        "not trusted"
                    }
                );
            }
            None => line += " | best fit: none yet",
        }
        match calibrator.calibration() {
            Some(used) => {
                let [x, y, z] = used.offset;
                line += &format!(
                    " | in use: offset ({x:.0}, {y:.0}, {z:.0}) uT, field {:.0} uT",
                    used.field
                );
            }
            None => line += " | in use: none",
        }
        line
    }

    /// Wipes the drawing.
    pub fn clear(&mut self) {
        self.strokes.clear();
        self.drawing = false;
    }

    /// Where the controller points, once it is connected and sending.
    pub fn pointer(&self) -> Option<Pointer> {
        self.last?;
        let q = self.orientation.quaternion();
        let origin = q.rotate(NOSE);
        let direction = q.rotate([0.0, 1.0, 0.0]);
        // Where the line from the nose leaves the dome.
        let along = dot(origin, direction);
        let reach =
            -along + (along * along - dot(origin, origin) + DOME_RADIUS * DOME_RADIUS).sqrt();
        let hit = normalize(add(origin, scale(direction, reach)))?;
        Some(Pointer { origin, hit })
    }

    #[cfg(test)]
    pub fn brush(&self) -> usize {
        self.brush
    }

    #[cfg(test)]
    pub fn size(&self) -> usize {
        self.size
    }

    #[cfg(test)]
    pub fn stroke_count(&self) -> usize {
        self.strokes.len()
    }

    pub fn point_count(&self) -> usize {
        self.strokes.iter().map(|s| s.points.len()).sum()
    }

    /// A line of status for the window's title bar.
    pub fn title(&self) -> String {
        match &self.link {
            Link::Searching => match &self.trouble {
                Some(trouble) => format!("Gear VR viewer: {trouble}"),
                None => {
                    "Gear VR viewer: searching. Press a button on the controller to wake it.".into()
                }
            },
            Link::Connected(name) => {
                let battery = self
                    .battery
                    .map_or(String::new(), |percent| format!(", battery {percent}%"));
                format!(
                    "{name}{battery} | {} brush, size {} of {} | {}",
                    BRUSHES[self.brush].0,
                    self.size + 1,
                    SIZES.len(),
                    self.heading_status()
                )
            }
        }
    }

    /// Fills `frame` with the picture at time `now`, for a view `aspect` times wider than tall.
    pub fn build(&self, now: f32, aspect: f32, frame: &mut Frame) {
        let mesh = &mut frame.mesh;
        mesh.clear();
        let connected = matches!(self.link, Link::Connected(_));
        let buttons = self.last.map_or(Buttons::NONE, |p| p.buttons);
        let brush = rgb(BRUSHES[self.brush].1);
        let pointer = self.pointer();

        // The backdrop: grid, drawing, the pointer's tail, and the ring where it lands.
        mesh.extend(&self.dome);
        // Strokes fade as Back is held, so you see the wipe coming and can let go.
        let wipe = self
            .back_since
            .map_or(0.0, |since| ((now - since) / CLEAR_HOLD).clamp(0.0, 1.0));
        for stroke in &self.strokes {
            let paint = Paint::glowing(rgb(BRUSHES[stroke.brush].1)).alpha(1.0 - wipe);
            let rungs = sphere_rungs(&stroke.points, DOME_RADIUS, |_| stroke.width, |_| paint);
            mesh.ribbon(&rungs);
            // Round ends; a stroke of a single point is just this dot.
            for end in [stroke.points.first(), stroke.points.last()]
                .into_iter()
                .flatten()
            {
                mesh.disc(
                    scale(*end, DOME_RADIUS),
                    scale(*end, -1.0),
                    stroke.width / 2.0,
                    14,
                    paint,
                );
            }
        }
        if let Some(pointer) = pointer {
            let tail: Vec<V3> = self.trail.iter().map(|(_, hit)| *hit).collect();
            let age = |i: usize| {
                let (seen, _) = self.trail[i];
                (1.0 - (now - seen) / TRAIL_SECONDS).clamp(0.0, 1.0)
            };
            let rungs = sphere_rungs(
                &tail,
                DOME_RADIUS,
                |i| 0.08 + 0.2 * age(i),
                |i| Paint::glowing(brush).alpha(0.55 * age(i) * age(i)),
            );
            mesh.ribbon(&rungs);

            let centre = scale(pointer.hit, DOME_RADIUS);
            let inward = scale(pointer.hit, -1.0);
            let inner = SIZES[self.size] / 2.0 + 0.3;
            mesh.ring(
                centre,
                inward,
                inner,
                inner + 0.22,
                40,
                Paint::glowing(brush),
            );
            if !buttons.trigger() {
                mesh.disc(centre, inward, 0.14, 12, Paint::glowing(brush));
            }
        }
        frame.backdrop = mesh.vertex_count();

        // Solid things in front: the controller and its pointer.
        let dim = if connected { 1.0 } else { 0.4 };
        let touch = self
            .last
            .and_then(|p| p.touch)
            .map(|touch| touch.normalized());
        let model = controller(buttons, touch, brush, dim);
        mesh.extend_rotated(&model, self.orientation.quaternion());

        if let Some(pointer) = pointer {
            let end = scale(pointer.hit, DOME_RADIUS);
            let direction = normalize(sub(end, pointer.origin)).unwrap_or([0.0, 1.0, 0.0]);
            let strength = if buttons.trigger() { 1.0 } else { 0.45 };
            let rung = |at: V3, width: f32, alpha: f32| {
                // Turn the ribbon's flat side toward the viewer.
                let toward = sub(CAMERA.eye, at);
                let side = normalize(cross(direction, toward)).unwrap_or([1.0, 0.0, 0.0]);
                let half = scale(side, width / 2.0);
                Rung {
                    left: sub(at, half),
                    right: add(at, half),
                    normal: normalize(toward).unwrap_or([0.0, 0.0, 1.0]),
                    paint: Paint::glowing(brush).alpha(alpha * strength),
                }
            };
            mesh.ribbon(&[rung(pointer.origin, 0.07, 0.35), rung(end, 0.3, 0.9)]);
        }

        palette(mesh, aspect, self.brush, dim);
    }
}

/// Cross-sections of a ribbon lying on a sphere, following `directions` (unit vectors from
/// its centre).
fn sphere_rungs(
    directions: &[V3],
    radius: f32,
    width: impl Fn(usize) -> f32,
    paint: impl Fn(usize) -> Paint,
) -> Vec<Rung> {
    let count = directions.len();
    let mut rungs = Vec::with_capacity(count);
    let mut last_side = None;
    for (i, direction) in directions.iter().enumerate() {
        let before = directions[i.saturating_sub(1)];
        let after = directions[(i + 1).min(count - 1)];
        // Across the ribbon is at right angles to both the way it runs and the way out.
        let Some(side) = normalize(cross(*direction, sub(after, before))).or(last_side) else {
            continue;
        };
        last_side = Some(side);
        let centre = scale(*direction, radius);
        let half = scale(side, width(i) / 2.0);
        rungs.push(Rung {
            left: sub(centre, half),
            right: add(centre, half),
            normal: scale(*direction, -1.0),
            paint: paint(i),
        });
    }
    rungs
}

/// The unit vector at a longitude (0 = straight ahead, positive to the right) and latitude
/// (positive up), both in degrees.
fn direction(longitude: f32, latitude: f32) -> V3 {
    let (lon, lat) = (longitude.to_radians(), latitude.to_radians());
    [lon.sin() * lat.cos(), lon.cos() * lat.cos(), lat.sin()]
}

/// 0 below `from`, 1 above `to`, and a smooth rise in between. `from` may be the larger.
fn smooth(from: f32, to: f32, x: f32) -> f32 {
    let t = ((x - from) / (to - from)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// The grid of longitude and latitude lines the pointer is seen against. It fades out toward
/// its edges, which are out of sight from the camera anyway.
fn dome() -> Mesh {
    const STEP: f32 = 2.5;
    let mut mesh = Mesh::default();
    let fade = |longitude: f32, latitude: f32| {
        smooth(100.0, 70.0, longitude.abs())
            * smooth(80.0, 55.0, latitude)
            * smooth(-65.0, -40.0, latitude)
    };
    let mut line = |points: Vec<(f32, f32)>, major: bool| {
        let directions: Vec<V3> = points
            .iter()
            .map(|&(lon, lat)| direction(lon, lat))
            .collect();
        let (color, width, alpha) = if major {
            (GRID_MAJOR, 0.24, 1.0)
        } else {
            (GRID, 0.16, 0.9)
        };
        let rungs = sphere_rungs(
            &directions,
            DOME_RADIUS,
            |_| width,
            |i| Paint::glowing(rgb(color)).alpha(alpha * fade(points[i].0, points[i].1)),
        );
        mesh.ribbon(&rungs);
    };
    let steps = |from: f32, to: f32| {
        let count = ((to - from) / STEP).round() as usize;
        (0..=count).map(move |i| from + i as f32 * STEP)
    };
    for tenth in -10..=10 {
        let longitude = tenth as f32 * 10.0;
        line(
            steps(-65.0, 80.0).map(|lat| (longitude, lat)).collect(),
            tenth == 0,
        );
    }
    for tenth in -6..=7 {
        let latitude = tenth as f32 * 10.0;
        line(
            steps(-100.0, 100.0).map(|lon| (lon, latitude)).collect(),
            tenth == 0,
        );
    }
    mesh
}

/// A short cylinder standing on the controller's top face: its top and its wall.
fn puck(mesh: &mut Mesh, top: V3, radius: f32, depth: f32, segments: usize, paint: Paint) {
    mesh.disc(top, [0.0, 0.0, 1.0], radius, segments, paint);
    let rim = |i: usize, z: f32| {
        let a = i as f32 / segments as f32 * TAU;
        [top[0] + radius * a.cos(), top[1] + radius * a.sin(), z]
    };
    for i in 0..segments {
        mesh.facet(
            &[
                rim(i, top[2]),
                rim(i + 1, top[2]),
                rim(i + 1, top[2] - depth),
                rim(i, top[2] - depth),
            ],
            [top[0], top[1], top[2] - depth / 2.0],
            paint,
        );
    }
}

/// The height of the body's top face at `y` along it.
fn top_at(y: f32) -> f32 {
    for pair in SECTIONS.windows(2) {
        let ((y0, _, top0, _), (y1, _, top1, _)) = (pair[0], pair[1]);
        if y <= y1 {
            let t = ((y - y0) / (y1 - y0)).clamp(0.0, 1.0);
            return top0 + (top1 - top0) * t;
        }
    }
    SECTIONS[SECTIONS.len() - 1].2
}

/// The controller in its own frame (x right, y forward, z up), with held buttons lit.
/// `touch` is the finger's place on the pad, each coordinate from -1 to 1.
fn controller(buttons: Buttons, touch: Option<(f32, f32)>, brush: [f32; 3], dim: f32) -> Mesh {
    let mut mesh = Mesh::default();
    let lit = |color: u32| Paint::lit(rgb(color)).dimmed(dim);
    let key = |held: bool| {
        if held {
            Paint::glowing(rgb(ACTIVE)).dimmed(dim)
        } else {
            lit(KEY)
        }
    };

    // The body: a skin stretched over rounded cross-sections.
    let outline = |&(y, half_width, top, bottom): &(f32, f32, f32, f32)| -> Vec<V3> {
        let (middle, half_height) = ((top + bottom) / 2.0, (top - bottom) / 2.0);
        (0..AROUND)
            .map(|i| {
                let (s, c) = ((i as f32 + 0.5) / AROUND as f32 * TAU).sin_cos();
                // Raising to a power below 1 squares the ellipse off toward a rounded box.
                let round = |v: f32| v.signum() * v.abs().powf(0.55);
                [half_width * round(c), y, middle + half_height * round(s)]
            })
            .collect()
    };
    let centre = |&(y, _, top, bottom): &(f32, f32, f32, f32)| [0.0, y, (top + bottom) / 2.0];
    let body = lit(BODY);
    for pair in SECTIONS.windows(2) {
        let (near, far) = (outline(&pair[0]), outline(&pair[1]));
        let inside = scale(add(centre(&pair[0]), centre(&pair[1])), 0.5);
        for i in 0..AROUND {
            let j = (i + 1) % AROUND;
            mesh.facet(&[near[i], near[j], far[j], far[i]], inside, body);
        }
    }
    let middle = [0.0, 0.0, 0.0];
    mesh.facet(&outline(&SECTIONS[0]), middle, body);
    mesh.facet(&outline(&SECTIONS[SECTIONS.len() - 1]), middle, body);

    // Touchpad, with the finger on it.
    let pad = if buttons.touchpad() {
        Paint::glowing(rgb(ACTIVE)).dimmed(dim)
    } else {
        lit(PAD)
    };
    puck(
        &mut mesh,
        [PAD_CENTRE[0], PAD_CENTRE[1], PAD_CENTRE[2] + 0.06],
        PAD_RADIUS,
        0.3,
        40,
        pad,
    );
    if let Some((x, y)) = touch {
        let finger = if buttons.touchpad() { PAD } else { ACTIVE };
        mesh.disc(
            [
                PAD_CENTRE[0] + x * PAD_RADIUS * 0.82,
                PAD_CENTRE[1] + y * PAD_RADIUS * 0.82,
                PAD_CENTRE[2] + 0.08,
            ],
            [0.0, 0.0, 1.0],
            0.26,
            20,
            Paint::glowing(rgb(finger)).dimmed(dim),
        );
    }

    // Back and Home behind the pad, then the two volume keys down the handle.
    for (y, radius, held) in [
        (0.5, 0.36, buttons.back()),
        (-0.4, 0.36, buttons.home()),
        (-1.7, 0.27, buttons.volume_up()),
        (-2.5, 0.27, buttons.volume_down()),
    ] {
        puck(
            &mut mesh,
            [0.0, y, top_at(y) + 0.06],
            radius,
            0.3,
            20,
            key(held),
        );
    }

    // Trigger: a wedge under the head.
    let profile = [(1.6, -0.7), (2.6, -1.8), (3.8, -0.55)];
    let inside = [0.0, 2.67, -0.9];
    let trigger = if buttons.trigger() {
        key(true)
    } else {
        lit(TRIGGER)
    };
    let at = |x: f32, (y, z): (f32, f32)| [x, y, z];
    for x in [-0.85, 0.85] {
        mesh.facet(&profile.map(|p| at(x, p)), inside, trigger);
    }
    for (a, b) in [(profile[0], profile[1]), (profile[1], profile[2])] {
        mesh.facet(
            &[at(-0.85, a), at(0.85, a), at(0.85, b), at(-0.85, b)],
            inside,
            trigger,
        );
    }

    // The spot the pointer leaves from, in the brush's colour.
    mesh.disc(
        [NOSE[0], NOSE[1] + 0.02, NOSE[2]],
        [0.0, 1.0, 0.0],
        0.24,
        16,
        Paint::glowing(brush).dimmed(dim),
    );
    mesh
}

/// The brush colours along the bottom left of the picture, the one in use ringed.
fn palette(mesh: &mut Mesh, aspect: f32, chosen: usize, dim: f32) {
    // A sheet just in front of the viewer; positions on it are in units of half its height.
    const DISTANCE: f32 = 2.0;
    let (forward, side, above) = CAMERA.axes();
    let half_height = DISTANCE * (CAMERA.fov_y / 2.0).tan();
    let facing = scale(forward, -1.0);
    let place = |x: f32, y: f32| {
        add(
            add(CAMERA.eye, scale(forward, DISTANCE)),
            add(
                scale(side, (x - aspect) * half_height),
                scale(above, (y - 1.0) * half_height),
            ),
        )
    };
    for (i, (_, color)) in BRUSHES.iter().enumerate() {
        let centre = place(0.13 + i as f32 * 0.105, 0.13);
        let paint = Paint::glowing(rgb(*color)).dimmed(dim);
        let radius = if i == chosen { 0.03 } else { 0.022 };
        mesh.disc(centre, facing, radius * half_height, 24, paint);
        if i == chosen {
            mesh.ring(
                centre,
                facing,
                0.04 * half_height,
                0.046 * half_height,
                32,
                paint,
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::{length, project};
    use gearvr_controller::sim::Simulator;

    /// A scene that has watched the simulated controller for `seconds`.
    fn watched(seconds: f64) -> (Scene, Simulator) {
        let mut scene = Scene::new();
        let mut controller = Simulator::new();
        scene.on_event(
            Event::Connected {
                name: Simulator::NAME.into(),
                battery: None,
            },
            0.0,
        );
        advance(&mut scene, &mut controller, seconds);
        (scene, controller)
    }

    fn advance(scene: &mut Scene, controller: &mut Simulator, until: f64) {
        while controller.elapsed() < until {
            let packet = controller.next_packet();
            scene.on_event(Event::Packet(packet), controller.elapsed() as f32);
        }
    }

    /// A packet from a controller lying still with `buttons` held.
    fn still(buttons: Buttons) -> Packet {
        let mut packet = Packet::default();
        for sample in &mut packet.samples {
            sample.accel = [0.0, 0.0, 9.80665];
        }
        packet.buttons = buttons;
        packet
    }

    #[test]
    fn nothing_points_anywhere_until_a_controller_sends_data() {
        let mut scene = Scene::new();
        assert!(scene.pointer().is_none());
        assert!(scene.title().contains("searching"));
        scene.on_event(
            Event::Connected {
                name: "Gear VR Controller(AB12)".into(),
                battery: Some(80),
            },
            0.0,
        );
        assert!(scene.pointer().is_none());
        assert_eq!(
            scene.title(),
            "Gear VR Controller(AB12), battery 80% | yellow brush, size 3 of 5 | learning compass 0%"
        );
        scene.on_event(Event::Packet(still(Buttons::NONE)), 0.1);
        let pointer = scene.pointer().unwrap();
        // Lying flat and untouched, it points straight ahead, a touch above level because
        // the nose sits above the centre.
        assert!(pointer.hit[1] > 0.999, "{pointer:?}");
    }

    #[test]
    fn the_title_says_what_the_magnetometer_is_doing() {
        let (scene, _) = watched(2.0);
        assert!(
            scene.title().contains("| learning compass "),
            "{}",
            scene.title()
        );

        let (mut scene, mut controller) = watched(10.0);
        assert!(
            scene.title().ends_with("| heading held"),
            "{}",
            scene.title()
        );

        scene.toggle_magnetometer();
        advance(&mut scene, &mut controller, 11.0);
        assert!(
            scene.title().ends_with("| magnetometer off"),
            "{}",
            scene.title()
        );

        scene.toggle_magnetometer();
        assert!(
            scene.title().ends_with("| learning compass 0%"),
            "{}",
            scene.title()
        );
    }

    #[test]
    fn the_diagnostics_show_the_magnetometer_being_learned() {
        assert_eq!(Scene::new().diagnostics(), "no data");

        let (scene, _) = watched(0.5);
        let early = scene.diagnostics();
        assert!(early.contains("| learning compass 0% |"), "{early}");
        // The simulated controller is never still, so there is nothing to tell its bias by.
        assert!(
            early.contains("deg | gyro bias unknown | reading ("),
            "{early}"
        );
        assert!(early.ends_with("| in use: none"), "{early}");

        let (scene, _) = watched(10.0);
        let later = scene.diagnostics();
        assert!(
            later.contains("| heading held | best fit: offset ("),
            "{later}"
        );
        assert!(later.contains(", trusted | in use: offset ("), "{later}");
    }

    #[test]
    fn the_pointer_follows_the_controller() {
        let (scene, controller) = watched(5.0);
        let truth = Simulator::pose_at(controller.elapsed()).rotate([0.0, 1.0, 0.0]);
        let hit = scene.pointer().unwrap().hit;
        let apart = dot(hit, truth).clamp(-1.0, 1.0).acos();
        assert!(
            apart < 0.15,
            "pointer is {apart} rad from where it should be"
        );
    }

    #[test]
    fn holding_the_trigger_paints_a_stroke_on_the_dome() {
        // The simulated trigger is held from 6.8 s to 7.6 s.
        let (scene, _) = watched(6.7);
        assert_eq!(scene.stroke_count(), 0);
        let (scene, _) = watched(8.0);
        assert_eq!(scene.stroke_count(), 1);
        let stroke = &scene.strokes[0];
        assert!(stroke.points.len() > 10, "{} points", stroke.points.len());
        for point in &stroke.points {
            assert!((length(*point) - 1.0).abs() < 1e-4);
        }
        // Letting go ended it: the next press starts a second stroke.
        assert!(!scene.drawing);
    }

    #[test]
    fn a_tap_on_back_keeps_the_drawing_and_a_hold_wipes_it() {
        // The simulated Back press lasts 0.4 s, from 8.4 s.
        let (mut scene, _) = watched(9.2);
        assert_eq!(scene.stroke_count(), 1);
        let hold = Buttons::BACK;
        scene.on_event(Event::Packet(still(hold)), 10.0);
        scene.on_event(Event::Packet(still(hold)), 10.0 + CLEAR_HOLD * 0.9);
        assert_eq!(scene.stroke_count(), 1);
        scene.on_event(Event::Packet(still(hold)), 10.0 + CLEAR_HOLD * 1.1);
        assert_eq!(scene.stroke_count(), 0);
    }

    #[test]
    fn the_touchpad_click_changes_colour_and_volume_changes_size() {
        // Click at 4.5 s, volume up at 9.6 s, volume down at 10.6 s.
        assert_eq!(watched(4.0).0.brush(), 0);
        assert_eq!(watched(5.0).0.brush(), 1);
        assert_eq!(watched(9.0).0.size(), DEFAULT_SIZE);
        assert_eq!(watched(10.2).0.size(), DEFAULT_SIZE + 1);
        assert_eq!(watched(11.5).0.size(), DEFAULT_SIZE);
    }

    #[test]
    fn changing_colour_mid_stroke_starts_a_new_stroke() {
        let mut scene = Scene::new();
        scene.on_event(
            Event::Connected {
                name: "c".into(),
                battery: None,
            },
            0.0,
        );
        scene.on_event(Event::Packet(still(Buttons::TRIGGER)), 0.1);
        scene.on_event(
            Event::Packet(still(Buttons::TRIGGER | Buttons::TOUCHPAD)),
            0.2,
        );
        assert_eq!(scene.stroke_count(), 2);
        assert_eq!(scene.strokes[0].brush, 0);
        assert_eq!(scene.strokes[1].brush, 1);
    }

    #[test]
    fn old_strokes_make_room_for_new_ones() {
        let mut scene = Scene::new();
        let spot = |i: usize| direction((i % 160) as f32 - 80.0, (i / 160) as f32 * 0.5);
        for stroke in 0..40 {
            scene.drawing = false;
            for i in 0..500 {
                scene.paint(spot(stroke * 500 + i));
            }
        }
        assert!(scene.point_count() <= MAX_POINTS);
        assert!(scene.stroke_count() < 40);
        // A single stroke that never ends is trimmed from its start instead.
        scene.clear();
        for i in 0..MAX_POINTS + 500 {
            scene.paint(spot(i));
        }
        assert_eq!((scene.stroke_count(), scene.point_count()), (1, MAX_POINTS));
    }

    #[test]
    fn losing_the_controller_ends_the_stroke_and_hides_the_pointer() {
        let (mut scene, _) = watched(7.2);
        assert!(scene.drawing);
        scene.on_event(Event::Disconnected, 7.3);
        assert!(!scene.drawing && scene.pointer().is_none());
        // The picture stays.
        assert_eq!(scene.stroke_count(), 1);
    }

    #[test]
    fn every_picture_is_whole_triangles_of_finite_numbers() {
        for seconds in [0.0, 3.0, 4.7, 7.2, 8.6] {
            let (scene, controller) = watched(seconds);
            let mut frame = Frame::default();
            scene.build(controller.elapsed() as f32, 1.6, &mut frame);
            assert_eq!(frame.mesh.data.len() % (Mesh::FLOATS * 3), 0);
            assert!(frame.backdrop % 3 == 0 && frame.backdrop < frame.mesh.vertex_count());
            assert!(frame.mesh.data.iter().all(|v| v.is_finite()));
            for vertex in frame.mesh.data.as_chunks::<{ Mesh::FLOATS }>().0 {
                let normal = [vertex[3], vertex[4], vertex[5]];
                assert!((length(normal) - 1.0).abs() < 1e-3, "normal {normal:?}");
                assert!((0.0..=1.0).contains(&vertex[9]), "alpha {}", vertex[9]);
            }
        }
    }

    #[test]
    fn the_controller_and_its_pointer_stay_in_the_picture() {
        let view = CAMERA.view_projection(1.6);
        let on_screen =
            |p: V3| project(&view, p).is_some_and(|s| s[0].abs() < 1.0 && s[1].abs() < 1.0);
        let mut scene = Scene::new();
        let mut controller = Simulator::new();
        scene.on_event(
            Event::Connected {
                name: "c".into(),
                battery: None,
            },
            0.0,
        );
        let (mut seen, mut total) = (0, 0);
        for step in 1..=250 {
            advance(&mut scene, &mut controller, step as f64 * 0.1);
            let pointer = scene.pointer().unwrap();
            assert!(on_screen(pointer.origin), "nose off screen at step {step}");
            total += 1;
            if on_screen(scale(pointer.hit, DOME_RADIUS)) {
                seen += 1;
            }
        }
        // The simulated controller swings wide; its pointer may leave at the extremes only.
        assert!(
            seen * 10 >= total * 9,
            "pointer on screen {seen} of {total}"
        );
    }

    #[test]
    fn the_palette_sits_in_the_bottom_left_corner_whatever_the_shape_of_the_window() {
        for aspect in [0.6, 1.0, 1.6, 2.4] {
            let view = CAMERA.view_projection(aspect);
            let mut mesh = Mesh::default();
            palette(&mut mesh, aspect, 0, 1.0);
            for vertex in mesh.data.as_chunks::<{ Mesh::FLOATS }>().0 {
                let s = project(&view, [vertex[0], vertex[1], vertex[2]]).unwrap();
                assert!(
                    -1.0 < s[0] && s[0] < 0.0 && -1.0 < s[1] && s[1] < -0.7,
                    "aspect {aspect}: {s:?}"
                );
            }
        }
    }
}
