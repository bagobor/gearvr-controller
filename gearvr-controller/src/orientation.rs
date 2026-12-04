//! Orientation tracking from the gyroscope and accelerometer, and optionally the magnetometer.
//!
//! [`Orientation`] runs a Madgwick filter: the gyroscope is integrated for fast response and
//! the accelerometer's sense of "up" corrects the drift in pitch and roll. On its own nothing
//! corrects the heading, so yaw drifts slowly; call [`Orientation::recenter`] to zero it.
//!
//! A real gyroscope reads a few degrees per second while at rest, which is most of that
//! drift. [`Orientation::update`] learns that bias whenever the controller is still for a
//! second, lying on a table for instance, and takes it off from then on.
//!
//! [`Orientation::use_magnetometer`] stops that drift. The magnetometer's raw readings are
//! useless for heading until its offset is known, so a [`MagCalibrator`] learns the offset
//! from the first few seconds of ordinary handling, and from then on the heading is held to
//! the surrounding magnetic field. Pitch and roll are never touched by the magnetometer.
//!
//! The world frame has **z** up. After [`Orientation::recenter`], world **y** is the direction
//! the controller pointed at that moment.

use std::f32::consts::{PI, TAU};
use std::ops::Mul;

use crate::bias::GyroBias;
use crate::magcal::MagCalibrator;
use crate::protocol::{elapsed_us, ImuSample, Packet, SAMPLE_INTERVAL_US};

/// A rotation as a unit quaternion.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Quat {
    pub w: f32,
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

impl Default for Quat {
    fn default() -> Quat {
        Quat::IDENTITY
    }
}

impl Quat {
    pub const IDENTITY: Quat = Quat {
        w: 1.0,
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };

    /// A right-handed rotation of `angle` radians about `axis` (which must be unit length).
    pub fn from_axis_angle(axis: [f32; 3], angle: f32) -> Quat {
        let (s, c) = (angle * 0.5).sin_cos();
        Quat {
            w: c,
            x: axis[0] * s,
            y: axis[1] * s,
            z: axis[2] * s,
        }
    }

    /// Builds the rotation with the given heading, pitch and roll (see [`Euler`]).
    pub fn from_euler(e: Euler) -> Quat {
        Quat::from_axis_angle([0.0, 0.0, 1.0], e.yaw)
            * Quat::from_axis_angle([1.0, 0.0, 0.0], e.pitch)
            * Quat::from_axis_angle([0.0, 1.0, 0.0], e.roll)
    }

    pub fn conjugate(self) -> Quat {
        Quat {
            w: self.w,
            x: -self.x,
            y: -self.y,
            z: -self.z,
        }
    }

    pub fn normalized(self) -> Quat {
        let n = (self.w * self.w + self.x * self.x + self.y * self.y + self.z * self.z).sqrt();
        if n > 0.0 {
            Quat {
                w: self.w / n,
                x: self.x / n,
                y: self.y / n,
                z: self.z / n,
            }
        } else {
            Quat::IDENTITY
        }
    }

    /// The rotation as a matrix, indexed `[row][column]`. Column `k` is where the
    /// controller's axis `k` points in the world.
    pub fn to_matrix(self) -> [[f32; 3]; 3] {
        let Quat { w, x, y, z } = self;
        [
            [
                1.0 - 2.0 * (y * y + z * z),
                2.0 * (x * y - w * z),
                2.0 * (x * z + w * y),
            ],
            [
                2.0 * (x * y + w * z),
                1.0 - 2.0 * (x * x + z * z),
                2.0 * (y * z - w * x),
            ],
            [
                2.0 * (x * z - w * y),
                2.0 * (y * z + w * x),
                1.0 - 2.0 * (x * x + y * y),
            ],
        ]
    }

    /// Rotates a vector from the controller's frame into the world frame.
    pub fn rotate(self, v: [f32; 3]) -> [f32; 3] {
        let m = self.to_matrix();
        [
            m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
            m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
            m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
        ]
    }

    /// Heading, pitch and roll of this rotation.
    pub fn euler(self) -> Euler {
        let m = self.to_matrix();
        Euler {
            yaw: (-m[0][1]).atan2(m[1][1]),
            pitch: m[2][1].clamp(-1.0, 1.0).asin(),
            roll: (-m[2][0]).atan2(m[2][2]),
        }
    }

    /// The angle in radians of the rotation that takes `self` to `other`.
    pub fn angle_to(self, other: Quat) -> f32 {
        let dot = self.w * other.w + self.x * other.x + self.y * other.y + self.z * other.z;
        2.0 * dot.abs().min(1.0).acos()
    }
}

impl Mul for Quat {
    type Output = Quat;
    /// `a * b` applies `b` first, then `a`.
    fn mul(self, r: Quat) -> Quat {
        Quat {
            w: self.w * r.w - self.x * r.x - self.y * r.y - self.z * r.z,
            x: self.w * r.x + self.x * r.w + self.y * r.z - self.z * r.y,
            y: self.w * r.y - self.x * r.z + self.y * r.w + self.z * r.x,
            z: self.w * r.z + self.x * r.y - self.y * r.x + self.z * r.w,
        }
    }
}

/// An orientation as three angles in radians.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Euler {
    /// Heading: positive when the tip swings to the left.
    pub yaw: f32,
    /// Positive when the tip points up.
    pub pitch: f32,
    /// Twist about the pointing direction: positive when the right edge dips.
    pub roll: f32,
}

/// Tracks the controller's orientation from its motion samples.
#[derive(Clone, Debug)]
pub struct Orientation {
    q: Quat,
    yaw_offset: f32,
    last_timestamp: Option<u32>,
    samples: u32,
    gain: f32,
    bias: GyroBias,
    compass: Option<Compass>,
}

/// What holding the heading with the magnetometer needs to remember.
#[derive(Clone, Debug, Default)]
struct Compass {
    calibrator: MagCalibrator,
    /// Which way the level part of the magnetic field points in the filter's world frame,
    /// as an angle about z. Fixed by the first usable reading; the heading is then held so
    /// that later readings point the same way.
    reference: Option<f32>,
    /// Turn all the way to the reference with the next usable reading.
    snap: bool,
    /// Whether the latest packet's reading was used.
    held: bool,
}

impl Default for Orientation {
    fn default() -> Orientation {
        Orientation::new()
    }
}

impl Orientation {
    /// How strongly the accelerometer corrects the gyroscope once the filter has settled.
    pub const DEFAULT_GAIN: f32 = 0.06;
    /// Gain used for the first [`Self::SETTLE_SAMPLES`] samples so the filter finds "up" quickly.
    const SETTLE_GAIN: f32 = 2.5;
    const SETTLE_SAMPLES: u32 = 150;
    /// Gaps longer than this (in µs) mean packets were lost; the nominal interval is used instead.
    const MAX_GAP_US: u32 = 100_000;
    /// How fast the magnetometer pulls the heading back, as the fraction of the error removed
    /// per second. Low enough that a wrong reading does little, and high enough to keep up
    /// with the gyroscope's drift.
    const HEADING_GAIN: f32 = 0.5;
    /// The level part of the magnetic field must be at least this fraction of the whole to
    /// say anything about heading. It is not near the magnetic poles.
    const MIN_LEVEL_FIELD: f32 = 0.15;

    pub fn new() -> Orientation {
        Orientation {
            q: Quat::IDENTITY,
            yaw_offset: 0.0,
            last_timestamp: None,
            samples: 0,
            gain: Orientation::DEFAULT_GAIN,
            bias: GyroBias::default(),
            compass: None,
        }
    }

    /// Turns holding the heading with the magnetometer on or off. It is off by default.
    ///
    /// While on, [`Orientation::update`] also learns the magnetometer's offset (see
    /// [`MagCalibrator`]). Until that is known, which takes a few seconds of turning the
    /// controller about, the heading drifts as it does without the magnetometer. Once it is
    /// known the heading stays where it is, without a jump, and stops drifting.
    ///
    /// Turning it off forgets what was learned.
    pub fn use_magnetometer(&mut self, on: bool) {
        if on == self.compass.is_some() {
            return;
        }
        if on {
            self.compass = Some(Compass {
                // What the gyroscope reads at rest is already known here.
                calibrator: MagCalibrator::with_bias(self.bias.clone()),
                ..Compass::default()
            });
        } else if self.compass.take().is_some_and(|compass| compass.snap) {
            // "Straight ahead" was being kept for the magnetometer to bring back after
            // `reset`. Without it, this is a reset without the magnetometer.
            self.yaw_offset = 0.0;
        }
    }

    /// The calibrator that learns the magnetometer's offset, for showing its progress.
    /// `None` unless [`Orientation::use_magnetometer`] is on.
    pub fn mag_calibrator(&self) -> Option<&MagCalibrator> {
        self.compass.as_ref().map(|compass| &compass.calibrator)
    }

    /// Whether the magnetometer is holding the heading right now. It is not while the offset
    /// is still being learned, or near a magnet.
    pub fn heading_held(&self) -> bool {
        self.compass.as_ref().is_some_and(|compass| compass.held)
    }

    /// Sets how strongly the accelerometer corrects the gyroscope. Higher values remove drift
    /// faster but let hand movement disturb pitch and roll more.
    pub fn set_gain(&mut self, gain: f32) {
        self.gain = gain;
    }

    /// Feeds all three samples of a packet, and its magnetometer reading if
    /// [`Orientation::use_magnetometer`] is on.
    ///
    /// Fed this way, the filter also learns the gyroscope's bias whenever the controller is
    /// still for a second and takes it off the samples (see [`Orientation::gyro_bias`]).
    pub fn update(&mut self, packet: &Packet) {
        self.bias.update(packet);
        let bias = self.bias.get();
        for sample in &packet.samples {
            self.update_sample(&ImuSample {
                gyro: [0, 1, 2].map(|k| sample.gyro[k] - bias[k]),
                ..*sample
            });
        }
        self.hold_heading(packet);
    }

    /// What the gyroscope reports while the controller is not turning, in rad/s, as learned
    /// from the packets so far. `None` until the controller has been still for a second.
    ///
    /// A real gyroscope reads a few degrees per second at rest, which turns the heading by
    /// itself. [`Orientation::update`] removes it once it is known.
    pub fn gyro_bias(&self) -> Option<[f32; 3]> {
        self.bias.known()
    }

    /// Turns the estimate about the vertical so that the magnetic field keeps pointing the
    /// way it did when it was first seen.
    fn hold_heading(&mut self, packet: &Packet) {
        let Some(compass) = &mut self.compass else {
            return;
        };
        compass.calibrator.update(packet);
        compass.held = false;
        if self.samples < Orientation::SETTLE_SAMPLES {
            // Which part of the field is level is not known before "up" is.
            return;
        }
        let Some(calibration) = compass.calibrator.calibration() else {
            return;
        };
        // All zeros is no reading, which the magnetometer sends for a moment after waking.
        if packet.mag == [0.0; 3] || !calibration.fits(packet.mag) {
            return;
        }
        let field = self.q.rotate(calibration.apply(packet.mag));
        if field[0].hypot(field[1]) < Orientation::MIN_LEVEL_FIELD * calibration.field {
            return;
        }
        let direction = field[1].atan2(field[0]);
        let reference = *compass.reference.get_or_insert(direction);
        // How far the estimate has turned away, brought into -π..π.
        let error = (direction - reference + PI).rem_euclid(TAU) - PI;
        let share = if compass.snap {
            1.0
        } else {
            Orientation::HEADING_GAIN * 3.0 * SAMPLE_INTERVAL_US as f32 * 1e-6
        };
        compass.snap = false;
        compass.held = true;
        self.q = (Quat::from_axis_angle([0.0, 0.0, 1.0], -error * share) * self.q).normalized();
    }

    /// Feeds one sample as it is. Samples must arrive in order.
    pub fn update_sample(&mut self, sample: &ImuSample) {
        let gap = match self.last_timestamp {
            Some(last) => elapsed_us(last, sample.timestamp_us),
            None => SAMPLE_INTERVAL_US,
        };
        self.last_timestamp = Some(sample.timestamp_us);
        let gap = if gap == 0 || gap > Orientation::MAX_GAP_US {
            SAMPLE_INTERVAL_US
        } else {
            gap
        };
        self.step(sample.gyro, sample.accel, gap as f32 * 1e-6);
    }

    /// Advances the filter by `dt` seconds with one gyroscope (rad/s) and accelerometer reading.
    pub fn step(&mut self, gyro: [f32; 3], accel: [f32; 3], dt: f32) {
        let Quat {
            w: q0,
            x: q1,
            y: q2,
            z: q3,
        } = self.q;
        let [gx, gy, gz] = gyro;

        // Rate of change from the gyroscope: q' = q * (0, gyro) / 2.
        let mut rate = [
            0.5 * (-q1 * gx - q2 * gy - q3 * gz),
            0.5 * (q0 * gx + q2 * gz - q3 * gy),
            0.5 * (q0 * gy - q1 * gz + q3 * gx),
            0.5 * (q0 * gz + q1 * gy - q2 * gx),
        ];

        let norm = accel.iter().map(|v| v * v).sum::<f32>().sqrt();
        if norm > 1e-6 {
            // Difference between where the estimate says "up" is and where the accelerometer says.
            let f = [
                2.0 * (q1 * q3 - q0 * q2) - accel[0] / norm,
                2.0 * (q0 * q1 + q2 * q3) - accel[1] / norm,
                1.0 - 2.0 * (q1 * q1 + q2 * q2) - accel[2] / norm,
            ];
            // Gradient of |f|² / 2 with respect to the quaternion.
            let mut s = [
                -2.0 * q2 * f[0] + 2.0 * q1 * f[1],
                2.0 * q3 * f[0] + 2.0 * q0 * f[1] - 4.0 * q1 * f[2],
                -2.0 * q0 * f[0] + 2.0 * q3 * f[1] - 4.0 * q2 * f[2],
                2.0 * q1 * f[0] + 2.0 * q2 * f[1],
            ];
            let s_norm = s.iter().map(|v| v * v).sum::<f32>().sqrt();
            if s_norm > 1e-9 {
                let gain = if self.samples < Orientation::SETTLE_SAMPLES {
                    Orientation::SETTLE_GAIN.max(self.gain)
                } else {
                    self.gain
                };
                for (r, s) in rate.iter_mut().zip(s.iter_mut()) {
                    *r -= gain * *s / s_norm;
                }
            }
        }

        self.q = Quat {
            w: q0 + rate[0] * dt,
            x: q1 + rate[1] * dt,
            y: q2 + rate[2] * dt,
            z: q3 + rate[3] * dt,
        }
        .normalized();
        self.samples = self.samples.saturating_add(1);
    }

    /// The current orientation: the rotation from the controller's frame to the world frame.
    pub fn quaternion(&self) -> Quat {
        Quat::from_axis_angle([0.0, 0.0, 1.0], -self.yaw_offset) * self.q
    }

    /// The current orientation as heading, pitch and roll.
    pub fn euler(&self) -> Euler {
        self.quaternion().euler()
    }

    /// Makes the direction the controller points now the new "straight ahead" (yaw 0).
    /// Pitch and roll are untouched because gravity already anchors them.
    ///
    /// With the magnetometer on but not holding the heading at this moment (just after
    /// [`Orientation::reset`], or near a magnet), the direction it would have pulled the
    /// heading back to is forgotten, so that it does not undo this.
    pub fn recenter(&mut self) {
        self.yaw_offset = self.q.euler().yaw;
        if let Some(compass) = &mut self.compass {
            if !compass.held {
                compass.reference = None;
                compass.snap = false;
            }
        }
    }

    /// Starts tracking afresh, for when the controller reconnects.
    ///
    /// The gyroscope's bias is kept. Without the magnetometer everything else is forgotten. With
    /// it, what was learned about the magnetometer is kept, and once the heading has been
    /// held "straight ahead" is kept too: the field still points the same way, so the
    /// heading comes back as it was.
    pub fn reset(&mut self) {
        let mut compass = self.compass.take();
        let yaw_offset = match &mut compass {
            Some(compass) if compass.reference.is_some() => {
                compass.snap = true;
                compass.held = false;
                self.yaw_offset
            }
            _ => 0.0,
        };
        // The packets to come do not follow on from the ones before.
        let mut bias = self.bias.clone();
        bias.interrupted();
        if let Some(compass) = &mut compass {
            compass.calibrator.interrupted();
        }
        *self = Orientation {
            gain: self.gain,
            bias,
            yaw_offset,
            compass,
            ..Orientation::new()
        };
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::protocol::CLOCK_WRAP_US;
    use crate::sim::Simulator;
    use std::f32::consts::FRAC_PI_2;

    const G: f32 = 9.80665;
    const DT: f32 = 0.00485;

    fn close(a: f32, b: f32, tolerance: f32) -> bool {
        (a - b).abs() <= tolerance
    }

    /// A simulated controller with an offset on its magnetometer, as real ones have.
    fn controller() -> Simulator {
        Simulator::new().with_mag_offset([-230.0, 180.0, -80.0])
    }

    /// The next packet, with a gyroscope that reads a little too much on every axis.
    fn drifting(controller: &mut Simulator) -> Packet {
        let mut packet = controller.next_packet();
        for sample in &mut packet.samples {
            for (rate, bias) in sample.gyro.iter_mut().zip([0.010, -0.020, 0.015]) {
                *rate += bias;
            }
        }
        packet
    }

    /// How far the estimated heading is from the simulator's true one. The two start out
    /// unrelated, so only a change in this means anything.
    fn heading_error(o: &Orientation, controller: &Simulator) -> f32 {
        (o.quaternion() * Simulator::pose_at(controller.elapsed()).conjugate())
            .euler()
            .yaw
    }

    fn wrap(angle: f32) -> f32 {
        (angle + PI).rem_euclid(TAU) - PI
    }

    #[test]
    fn euler_round_trips() {
        let e = Euler {
            yaw: 0.7,
            pitch: -0.4,
            roll: 1.1,
        };
        let back = Quat::from_euler(e).euler();
        assert!(
            close(back.yaw, e.yaw, 1e-5)
                && close(back.pitch, e.pitch, 1e-5)
                && close(back.roll, e.roll, 1e-5)
        );
    }

    #[test]
    fn euler_signs_match_the_docs() {
        let left = Quat::from_euler(Euler {
            yaw: 0.5,
            ..Euler::default()
        })
        .rotate([0.0, 1.0, 0.0]);
        assert!(
            left[0] < 0.0,
            "positive yaw swings the tip toward -x (left)"
        );
        let up = Quat::from_euler(Euler {
            pitch: 0.5,
            ..Euler::default()
        })
        .rotate([0.0, 1.0, 0.0]);
        assert!(up[2] > 0.0, "positive pitch lifts the tip");
        let roll = Quat::from_euler(Euler {
            roll: 0.5,
            ..Euler::default()
        })
        .rotate([1.0, 0.0, 0.0]);
        assert!(roll[2] < 0.0, "positive roll dips the right edge");
    }

    #[test]
    fn lying_flat_stays_level() {
        let mut o = Orientation::new();
        for _ in 0..500 {
            o.step([0.0; 3], [0.0, 0.0, G], DT);
        }
        assert!(o.quaternion().angle_to(Quat::IDENTITY) < 1e-3);
    }

    #[test]
    fn finds_up_from_the_accelerometer() {
        // Tip straight up: gravity's reaction is along the controller's +y axis.
        let mut o = Orientation::new();
        for _ in 0..600 {
            o.step([0.0; 3], [0.0, G, 0.0], DT);
        }
        assert!(
            close(o.euler().pitch, FRAC_PI_2, 0.03),
            "pitch {}",
            o.euler().pitch
        );

        // Rolled 90° so the right edge points down: the reaction is along -x.
        let mut o = Orientation::new();
        for _ in 0..600 {
            o.step([0.0; 3], [-G, 0.0, 0.0], DT);
        }
        let e = o.euler();
        assert!(
            close(e.roll, FRAC_PI_2, 0.03) && close(e.pitch, 0.0, 0.03),
            "{e:?}"
        );
    }

    #[test]
    fn integrates_the_gyroscope() {
        let mut o = Orientation::new();
        // 0.5 rad/s about the up axis for one second.
        let steps = (1.0 / DT).round() as usize;
        for _ in 0..steps {
            o.step([0.0, 0.0, 0.5], [0.0, 0.0, G], DT);
        }
        let e = o.euler();
        assert!(close(e.yaw, 0.5 * steps as f32 * DT, 1e-3), "{e:?}");
        assert!(close(e.pitch, 0.0, 1e-3) && close(e.roll, 0.0, 1e-3));
    }

    #[test]
    fn recenter_zeroes_only_the_heading() {
        let mut o = Orientation::new();
        for _ in 0..300 {
            o.step([0.0, 0.0, 1.0], [0.0, G * 0.5, G * 0.866], DT);
        }
        let before = o.euler();
        assert!(before.yaw.abs() > 0.5);
        o.recenter();
        let after = o.euler();
        assert!(close(after.yaw, 0.0, 1e-4));
        assert!(close(after.pitch, before.pitch, 1e-4) && close(after.roll, before.roll, 1e-4));
    }

    #[test]
    fn uses_device_timestamps() {
        let sample = |t: u32| ImuSample {
            timestamp_us: t,
            accel: [0.0, 0.0, G],
            gyro: [0.0, 0.0, 1.0],
        };

        // 100 samples 10 ms apart, across the controller's clock starting again from zero.
        let mut o = Orientation::new();
        let start = CLOCK_WRAP_US - 500_000;
        for i in 0..=100u32 {
            o.update_sample(&sample((start + i * 10_000) % CLOCK_WRAP_US));
        }
        // The first sample has no predecessor and counts as one nominal interval.
        let expected = 1.0 + SAMPLE_INTERVAL_US as f32 * 1e-6;
        assert!(
            close(o.euler().yaw, expected, 2e-3),
            "yaw {}",
            o.euler().yaw
        );

        // A long gap (lost packets) must not be integrated as if the rate held throughout.
        let mut o = Orientation::new();
        o.update_sample(&sample(0));
        o.update_sample(&sample(5_000_000));
        assert!(o.euler().yaw < 0.02);
    }

    #[test]
    fn a_gyroscope_that_reads_wrong_at_rest_does_not_turn_the_heading() {
        // What a real controller's gyroscope read while it lay on a table.
        const BIAS: [f32; 3] = [-0.032, 0.039, -0.012];
        let mut o = Orientation::new();
        let mut early = 0.0;
        for i in 0..69 * 62u32 {
            let sample = |n: u32| ImuSample {
                timestamp_us: (3 * i + n) * SAMPLE_INTERVAL_US,
                gyro: BIAS,
                accel: [0.0, 0.0, G],
            };
            o.update(&Packet {
                samples: [0, 1, 2].map(sample),
                mag: [158.0, 287.0, 78.0],
                ..Packet::default()
            });
            if i == 69 * 2 {
                early = o.euler().yaw;
            }
        }
        let learned = o.gyro_bias().expect("a minute of lying still");
        for (learned, real) in learned.iter().zip(BIAS) {
            assert!(close(*learned, real, 1e-4), "{learned} against {real}");
        }
        // Left in, the bias would have turned it 0.7 rad in that minute.
        let drift = wrap(o.euler().yaw - early);
        assert!(drift.abs() < 0.01, "drifted {drift} rad");
    }

    #[test]
    fn the_magnetometer_stops_the_heading_drifting() {
        let drift = |magnetometer: bool| {
            let mut controller = controller();
            let mut o = Orientation::new();
            o.use_magnetometer(magnetometer);
            let mut early = None;
            while controller.elapsed() < 90.0 {
                o.update(&drifting(&mut controller));
                if early.is_none() && controller.elapsed() >= 15.0 {
                    early = Some(heading_error(&o, &controller));
                }
            }
            assert_eq!(o.heading_held(), magnetometer);
            wrap(heading_error(&o, &controller) - early.unwrap())
        };
        let (without, with) = (drift(false), drift(true));
        assert!(without.abs() > 0.5, "drifted {without} rad without");
        assert!(with.abs() < 0.1, "drifted {with} rad with");
    }

    #[test]
    fn the_heading_does_not_jump_when_the_magnetometer_takes_over() {
        let mut controller = controller();
        let mut o = Orientation::new();
        o.use_magnetometer(true);
        assert!(o.mag_calibrator().is_some());
        let mut last = None;
        let mut took_over = false;
        while controller.elapsed() < 30.0 {
            o.update(&drifting(&mut controller));
            let now = heading_error(&o, &controller);
            if controller.elapsed() > 2.0 {
                if let Some(last) = last {
                    assert!(wrap(now - last).abs() < 0.01, "jumped {}", now - last);
                }
                last = Some(now);
            }
            took_over |= o.heading_held();
        }
        assert!(took_over);
    }

    #[test]
    fn a_magnet_does_not_turn_the_heading() {
        let mut controller = controller();
        let mut o = Orientation::new();
        o.use_magnetometer(true);
        while controller.elapsed() < 20.0 {
            o.update(&controller.next_packet());
        }
        assert!(o.heading_held());
        let before = heading_error(&o, &controller);

        while controller.elapsed() < 25.0 {
            // A magnet has a place in the room, so the controller sees its field turn.
            let magnet = Simulator::pose_at(controller.elapsed())
                .conjugate()
                .rotate([60.0, 20.0, 30.0]);
            let mut packet = controller.next_packet();
            packet.mag = [0, 1, 2].map(|k| packet.mag[k] + magnet[k]);
            o.update(&packet);
            assert!(!o.heading_held());
        }
        let after = heading_error(&o, &controller);
        assert!(
            wrap(after - before).abs() < 0.02,
            "turned {}",
            after - before
        );

        o.update(&controller.next_packet());
        assert!(o.heading_held());
    }

    #[test]
    fn straight_ahead_survives_a_reconnect() {
        let mut controller = controller();
        let mut o = Orientation::new();
        o.use_magnetometer(true);
        while controller.elapsed() < 20.0 {
            o.update(&controller.next_packet());
        }
        o.recenter();
        let before = heading_error(&o, &controller);

        // The controller keeps moving while it is away.
        while controller.elapsed() < 27.0 {
            controller.next_packet();
        }
        o.reset();
        while controller.elapsed() < 30.0 {
            o.update(&controller.next_packet());
        }
        let after = heading_error(&o, &controller);
        assert!(
            wrap(after - before).abs() < 0.05,
            "moved {}",
            after - before
        );
    }

    #[test]
    fn recentering_before_the_magnetometer_takes_hold_again_is_kept() {
        let mut controller = controller();
        let mut o = Orientation::new();
        o.use_magnetometer(true);
        while controller.elapsed() < 20.0 {
            o.update(&controller.next_packet());
        }
        o.recenter();

        // It reconnects, and Home is pressed before the filter has found "up" again.
        while controller.elapsed() < 27.0 {
            controller.next_packet();
        }
        o.reset();
        while controller.elapsed() < 27.5 {
            o.update(&controller.next_packet());
        }
        assert!(!o.heading_held());
        o.recenter();
        let before = heading_error(&o, &controller);
        while controller.elapsed() < 31.0 {
            o.update(&controller.next_packet());
        }
        assert!(o.heading_held());
        let after = heading_error(&o, &controller);
        assert!(
            wrap(after - before).abs() < 0.05,
            "moved {}",
            after - before
        );
    }

    #[test]
    fn turning_the_magnetometer_on_passes_the_gyroscope_bias_along() {
        let mut o = Orientation::new();
        for i in 0..69 * 2u32 {
            let sample = |n: u32| ImuSample {
                timestamp_us: (3 * i + n) * SAMPLE_INTERVAL_US,
                gyro: [-0.032, 0.039, -0.012],
                accel: [0.0, 0.0, G],
            };
            o.update(&Packet {
                samples: [0, 1, 2].map(sample),
                mag: [158.0, 287.0, 78.0],
                ..Packet::default()
            });
        }
        assert!(o.gyro_bias().is_some());
        o.use_magnetometer(true);
        assert_eq!(o.mag_calibrator().unwrap().gyro_bias(), o.gyro_bias());
    }

    #[test]
    fn turning_the_magnetometer_off_after_a_reconnect_forgets_straight_ahead() {
        let mut controller = controller();
        let mut o = Orientation::new();
        o.use_magnetometer(true);
        while controller.elapsed() < 20.0 {
            o.update(&controller.next_packet());
        }
        o.recenter();
        assert!(o.yaw_offset != 0.0);

        // Kept for the magnetometer to bring back, which it now never will.
        o.reset();
        assert!(o.yaw_offset != 0.0);
        o.use_magnetometer(false);
        assert_eq!(o.yaw_offset, 0.0);
    }

    #[test]
    fn an_empty_reading_does_not_turn_the_heading() {
        // An offset as strong as the field, so a reading of all zeros has the right strength.
        let strength = Simulator::FIELD.iter().map(|v| v * v).sum::<f32>().sqrt();
        let mut controller = Simulator::new().with_mag_offset([0.0, strength, 0.0]);
        let mut o = Orientation::new();
        o.use_magnetometer(true);
        while controller.elapsed() < 20.0 {
            o.update(&controller.next_packet());
        }
        assert!(o.heading_held());
        while controller.elapsed() < 21.0 {
            let mut packet = controller.next_packet();
            packet.mag = [0.0; 3];
            o.update(&packet);
            assert!(!o.heading_held());
        }
    }

    #[test]
    fn reset_without_the_magnetometer_forgets_straight_ahead() {
        let mut o = Orientation::new();
        for _ in 0..300 {
            o.step([0.0, 0.0, 1.0], [0.0, 0.0, G], DT);
        }
        o.recenter();
        o.reset();
        for _ in 0..300 {
            o.step([0.0; 3], [0.0, 0.0, G], DT);
        }
        assert!(close(o.euler().yaw, 0.0, 1e-3));
    }
}
