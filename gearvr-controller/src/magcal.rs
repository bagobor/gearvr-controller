//! Learning the magnetometer's offset while the controller is in use.
//!
//! What the magnetometer reads is the surrounding field plus a constant offset from the
//! controller's own batteries and parts. The offset is several times stronger than the
//! Earth's field and differs from one controller to the next, so a raw reading says nothing
//! about heading until the offset is known.
//!
//! [`MagCalibrator`] finds the offset from ordinary handling; there is no figure-of-eight
//! routine. It leans on the gyroscope: while the controller turns, a steady field must appear
//! to turn the opposite way by exactly the measured angle, and only the true offset makes the
//! readings do that. A few seconds of turning about more than one axis is enough.
//!
//! Before reporting a result it checks that the readings, with the offset removed, do turn
//! as the gyroscope says and all have about the same strength. A magnetometer whose axes are
//! not the gyroscope's fails the first check for nearly any motion, and then nothing is
//! reported. [`MagCalibrator::estimate`] shows the numbers behind that decision.
//!
//! A real gyroscope reads a few degrees per second while at rest. That bias is learned by
//! itself whenever the controller is still for a second, lying on a table for instance, and
//! taken off. Until then gentle motion may not be enough for a result; lively motion is.
//!
//! Once there is a result, readings of the wrong strength are left out, so passing a magnet
//! does no harm. If they keep coming, the offset itself has changed (new batteries, another
//! controller) and learning starts again.
//!
//! Only the offset is corrected. Each axis also has a slightly different sensitivity, which
//! is left alone; it costs a few degrees of heading, depending on how the controller is held.
//!
//! ```
//! use gearvr_controller::{sim::Simulator, MagCalibrator};
//!
//! let mut controller = Simulator::new().with_mag_offset([-230.0, 180.0, -80.0]);
//! let mut calibrator = MagCalibrator::new();
//! while controller.elapsed() < 10.0 {
//!     calibrator.update(&controller.next_packet());
//! }
//! let calibration = calibrator.calibration().expect("ten seconds of motion is plenty");
//! assert!((calibration.offset[0] + 230.0).abs() < 2.0);
//! ```

use std::collections::VecDeque;
use std::ops::RangeInclusive;

use crate::bias::GyroBias;
use crate::orientation::Quat;
use crate::protocol::{elapsed_us, Packet, SAMPLE_INTERVAL_US};

/// What [`MagCalibrator`] learned.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MagCalibration {
    /// What the magnetometer reads when there is no field at all, in µT (x, y, z).
    pub offset: [f32; 3],
    /// Strength of the surrounding field in µT. The Earth's is between 25 and 65.
    pub field: f32,
}

impl MagCalibration {
    /// How far a reading's strength may be from [`Self::field`], as a fraction of it, and
    /// still count as the same field.
    const TOLERANCE: f32 = 0.25;

    /// Removes the offset from a raw reading, leaving the surrounding field in µT.
    pub fn apply(&self, raw: [f32; 3]) -> [f32; 3] {
        [0, 1, 2].map(|k| raw[k] - self.offset[k])
    }

    /// Whether a raw reading has the strength this calibration expects. It does not near a
    /// magnet or a lump of iron, and such a reading says nothing about heading.
    pub fn fits(&self, raw: [f32; 3]) -> bool {
        let strength = self.apply(raw).iter().map(|v| v * v).sum::<f32>().sqrt();
        (strength - self.field).abs() <= MagCalibration::TOLERANCE * self.field
    }
}

/// Learns the magnetometer's offset from the packets of a controller in use.
///
/// Feed it every packet with [`MagCalibrator::update`]. It keeps adjusting for as long as it
/// is fed, so a slow change in the offset is followed and a sudden one is noticed.
#[derive(Clone, Debug, Default)]
pub struct MagCalibrator {
    /// What the readings that fit together say, fading over a minute of motion.
    settled: Sums,
    /// What every reading of the last few seconds says, to notice a changed offset.
    recent: Sums,
    /// The last [`Self::WINDOW`] packets and the one before them.
    window: VecDeque<Entry>,
    /// How the controller has turned since the first packet, from the gyroscope alone.
    pose: Quat,
    /// What the gyroscope reads at rest, which is taken off before following the turning.
    bias: GyroBias,
    last_sample: Option<u32>,
    best: Option<MagCalibration>,
    /// Seconds of motion during which readings did not fit `best`.
    misfit: f64,
}

/// What [`MagCalibrator`] makes of the readings so far, believed or not, with the numbers it
/// is judged by. Meant for showing why there is no calibration yet.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MagEstimate {
    /// The offset that fits best, in µT.
    pub offset: [f32; 3],
    /// Mean strength of the readings about that offset, in µT.
    pub field: f32,
    /// How much turning backs the offset in its least certain direction, in rad²·s. More
    /// turning about more axes raises it.
    pub turning: f32,
    /// Spread in strength of the readings about the offset, as a fraction of the field.
    /// Near 0 when the readings lie on a sphere.
    pub spread: f32,
    /// How badly the readings turn compared with what the gyroscope says, on a scale where
    /// 0 is a perfect match and 1 is no relation at all.
    pub mismatch: f32,
}

impl MagEstimate {
    /// Whether this estimate is good enough to be used.
    pub fn trusted(&self) -> bool {
        self.turning >= MagCalibrator::MIN_TURNING && self.fits(1.0)
    }

    /// Whether the readings fit the offset, with the limits widened by `slack`.
    fn fits(&self, slack: f32) -> bool {
        MagCalibrator::FIELD_RANGE.contains(&self.field)
            && self.spread <= MagCalibrator::MAX_SPREAD * slack
            && self.mismatch <= MagCalibrator::MAX_MISMATCH * slack
    }

    fn calibration(&self) -> MagCalibration {
        MagCalibration {
            offset: self.offset,
            field: self.field,
        }
    }
}

/// One packet as the calibrator keeps it.
#[derive(Clone, Copy, Debug)]
struct Entry {
    stamp: u32,
    reading: [f64; 3],
    pose: Quat,
    /// Whether the reading fitted the accepted offset when it arrived.
    fits: bool,
}

impl MagCalibrator {
    /// The turn (rad) wanted between the two readings of a comparison. Enough to stand out
    /// from the sensor's noise, and small enough that turning the wrong way cannot pass for
    /// turning the right way, as half a turn would.
    const TURN: f64 = 1.0;
    /// How many packets back a comparison may reach for that turn (about a second).
    const WINDOW: usize = 69;
    /// How long, in seconds of motion, a reading keeps its influence.
    const MEMORY_S: f64 = 60.0;
    /// The same for the estimate that watches for a changed offset.
    const RECENT_S: f64 = 15.0;
    /// Below this turning rate (rad/s) the controller counts as resting and nothing is learned.
    const MOVING: f64 = 0.1;
    /// Samples further apart than this (µs) mean packets were lost.
    const MAX_GAP_US: u32 = 100_000;
    /// Turning needed before an offset is believed, in rad²·s.
    const MIN_TURNING: f32 = 0.2;
    /// Largest spread in strength a believable offset may leave, as a fraction of the field.
    const MAX_SPREAD: f32 = 0.08;
    /// Largest [`MagEstimate::mismatch`] a believable offset may leave.
    const MAX_MISMATCH: f32 = 0.2;
    /// An accepted offset is kept while the readings fit it within the limits times this.
    const KEEP_SLACK: f32 = 1.5;
    /// Field strengths (µT) that can be the Earth's, with room for an imprecise scale.
    const FIELD_RANGE: RangeInclusive<f32> = 10.0..=150.0;
    /// Readings needed before their spread means anything.
    const MIN_READINGS: f64 = 30.0;
    /// A reading this far (µT) from the one before it is a glitch; turning cannot do that.
    const MAX_STEP: f64 = 20.0;
    /// Turning needed before the last few seconds are believed over what was learned
    /// before, in rad²·s. More than [`Self::MIN_TURNING`], because being wrong costs more.
    const WATCH_TURNING: f32 = 0.4;
    /// The offset counts as changed when the last few seconds put it this far from the
    /// accepted one, as a fraction of the field.
    const CHANGED: f32 = 0.35;
    /// After this many seconds of readings that do not fit the accepted offset, learning
    /// starts again.
    const MAX_MISFIT_S: f64 = 10.0;

    pub fn new() -> MagCalibrator {
        MagCalibrator::default()
    }

    /// A calibrator that starts out knowing what the gyroscope reads at rest.
    pub(crate) fn with_bias(bias: GyroBias) -> MagCalibrator {
        MagCalibrator {
            bias,
            ..MagCalibrator::new()
        }
    }

    /// The packets to come do not follow on from the ones before, as after a reconnect.
    /// Everything learned is kept.
    pub(crate) fn interrupted(&mut self) {
        self.window.clear();
        self.last_sample = None;
        self.bias.interrupted();
    }

    #[cfg(test)]
    pub(crate) fn gyro_bias(&self) -> Option<[f32; 3]> {
        self.bias.known()
    }

    /// Feeds one packet. Packets must arrive in order.
    pub fn update(&mut self, packet: &Packet) {
        // Follow the turning with the gyroscope alone. It drifts, but over the second at
        // most that a comparison spans the drift does not matter once the bias is off.
        self.bias.update(packet);
        let bias = self.bias.get();
        for sample in &packet.samples {
            let gap = match self.last_sample {
                Some(last) => elapsed_us(last, sample.timestamp_us),
                None => SAMPLE_INTERVAL_US,
            };
            self.last_sample = Some(sample.timestamp_us);
            if gap == 0 || gap > MagCalibrator::MAX_GAP_US {
                // Packets were lost, and with them how the controller turned meanwhile.
                self.window.clear();
                continue;
            }
            let gyro = [0, 1, 2].map(|k| sample.gyro[k] - bias[k]);
            let rate = gyro.iter().map(|v| v * v).sum::<f32>().sqrt();
            if rate > 0.0 {
                let turn = Quat::from_axis_angle(gyro.map(|v| v / rate), rate * gap as f32 * 1e-6);
                self.pose = (self.pose * turn).normalized();
            }
        }

        if packet.mag == [0.0; 3] {
            // No reading: the magnetometer sends zeros for its first packets after waking.
            return;
        }
        let entry = Entry {
            stamp: packet.samples[2].timestamp_us,
            reading: packet.mag.map(f64::from),
            pose: self.pose,
            fits: self.best.is_none_or(|best| best.fits(packet.mag)),
        };
        let Some(&prev) = self.window.back() else {
            self.window.push_back(entry);
            return;
        };
        let change = [0, 1, 2].map(|k| entry.reading[k] - prev.reading[k]);
        // After a run of empty readings the last one kept is too old to compare with: the
        // gyroscope's drift since then is no longer small.
        let stale = elapsed_us(prev.stamp, entry.stamp) > MagCalibrator::MAX_GAP_US;
        if stale || dot(change, change) > MagCalibrator::MAX_STEP * MagCalibrator::MAX_STEP {
            self.window.clear();
            self.window.push_back(entry);
            return;
        }
        self.window.push_back(entry);
        if self.window.len() > MagCalibrator::WINDOW + 1 {
            self.window.pop_front();
        }

        // Compare with the latest reading taken a good turn away, or with the oldest one
        // kept when the controller is turning too slowly for that.
        let turn_since = |old: &Entry| entry.pose.conjugate() * old.pose;
        let angle_of = |turn: Quat| 2.0 * (turn.w.abs().min(1.0) as f64).acos();
        let mut earlier = self.window.iter().rev().skip(1);
        let old = match earlier.find(|old| angle_of(turn_since(old)) >= MagCalibrator::TURN) {
            Some(old) => *old,
            None if self.window.len() > MagCalibrator::WINDOW => self.window[0],
            None => return,
        };

        // A steady field looks the same from both poses once the turn between them is
        // undone: m_now - offset = D (m_old - offset), with D the turn. So
        // (I - D) offset = m_now - D m_old.
        let turn = turn_since(&old);
        let span = elapsed_us(old.stamp, entry.stamp) as f64 * 1e-6;
        if angle_of(turn) < MagCalibrator::MOVING * span {
            return;
        }
        let dt = elapsed_us(prev.stamp, entry.stamp) as f64 * 1e-6;
        let d = turn.to_matrix().map(|row| row.map(f64::from));
        let step = Step {
            reading: entry.reading,
            lhs: [0, 1, 2].map(|i| [0, 1, 2].map(|j| if i == j { 1.0 } else { 0.0 } - d[i][j])),
            rhs: [0, 1, 2].map(|i| entry.reading[i] - dot(d[i], old.reading)),
            weight: dt,
            dt,
        };

        self.recent.add(&step, MagCalibrator::RECENT_S);
        if entry.fits && old.fits {
            self.settled.add(&step, MagCalibrator::MEMORY_S);
            self.misfit = (self.misfit - dt).max(0.0);
        } else if !entry.fits {
            self.misfit += dt;
        }
        self.judge();
    }

    /// The offset learned so far, or `None` while there is not enough motion to go on or the
    /// readings do not fit together.
    pub fn calibration(&self) -> Option<MagCalibration> {
        self.best
    }

    /// What the readings say so far, whether or not it is believed. `None` until there has
    /// been turning about more than one axis.
    pub fn estimate(&self) -> Option<MagEstimate> {
        self.settled.estimate()
    }

    /// How much of the motion needed for a calibration has been seen, from 0 to 1. It can be
    /// 1 with no calibration, when the readings do not fit together.
    pub fn progress(&self) -> f32 {
        let turning = self.estimate().map_or(0.0, |e| e.turning);
        (turning / MagCalibrator::MIN_TURNING).clamp(0.0, 1.0)
    }

    /// Forgets everything learned.
    pub fn reset(&mut self) {
        *self = MagCalibrator::new();
    }

    /// Decides what to report after a new reading.
    fn judge(&mut self) {
        let settled = self.settled.estimate().filter(MagEstimate::trusted);
        let recent = self.recent.estimate();
        // Recent readings that do not agree among themselves straddle a change. Start the
        // watch again so that it sees only what came after.
        let enough = |e: &MagEstimate| e.turning >= MagCalibrator::WATCH_TURNING;
        if recent.is_some_and(|e| enough(&e) && !e.trusted()) {
            self.recent = Sums::default();
        }
        let recent = recent.filter(|e| enough(e) && e.trusted());

        // The last few seconds agree among themselves on an offset that is not the accepted
        // one: the offset has changed, and what was learned before no longer applies.
        if let Some(recent) = recent {
            let changed = match self.best {
                Some(best) => {
                    let apart = (0..3)
                        .map(|k| (recent.offset[k] - best.offset[k]).powi(2))
                        .sum::<f32>()
                        .sqrt();
                    apart > MagCalibrator::CHANGED * best.field
                }
                None => settled.is_none(),
            };
            if changed {
                self.settled = self.recent.clone();
                self.best = Some(recent.calibration());
                self.misfit = 0.0;
                return;
            }
        }

        if let Some(settled) = settled {
            self.best = Some(settled.calibration());
        } else if let Some(best) = self.best {
            // Too little turning lately to improve on the accepted offset. It stays for as
            // long as the readings still fit it.
            let still_fits = self
                .settled
                .judge(best.offset.map(f64::from), 0.0)
                .is_some_and(|e| e.fits(MagCalibrator::KEEP_SLACK));
            if !still_fits {
                self.best = None;
            }
        }

        if self.misfit > MagCalibrator::MAX_MISFIT_S {
            *self = MagCalibrator {
                window: std::mem::take(&mut self.window),
                // The gyroscope has not changed, whatever happened to the magnetometer.
                bias: std::mem::take(&mut self.bias),
                pose: self.pose,
                last_sample: self.last_sample,
                ..MagCalibrator::new()
            };
        }
    }
}

/// One comparison of two readings: `lhs * offset = rhs`.
struct Step {
    reading: [f64; 3],
    lhs: [[f64; 3]; 3],
    rhs: [f64; 3],
    weight: f64,
    /// Seconds since the previous step.
    dt: f64,
}

/// Running sums over readings, from which an offset and its quality follow.
#[derive(Clone, Debug, Default)]
struct Sums {
    /// "The field turns as the gyroscope says", as least squares: `turn_a * offset = turn_r`.
    turn_a: [[f64; 3]; 3],
    turn_r: [f64; 3],
    turn_rr: f64,
    /// "The readings lie on a sphere", kept to judge any candidate offset. Readings are
    /// taken relative to `origin` to keep the numbers small.
    shell_a: [[f64; 4]; 4],
    shell_r: [f64; 4],
    shell_rr: f64,
    origin: Option<[f64; 3]>,
}

impl Sums {
    /// Takes in one step, after letting what is there fade with a time constant of `memory`
    /// seconds.
    fn add(&mut self, step: &Step, memory: f64) {
        let keep = (-step.dt / memory).exp();
        let sums = (self.turn_a.iter_mut().flatten())
            .chain(self.turn_r.iter_mut())
            .chain(std::iter::once(&mut self.turn_rr))
            .chain(self.shell_a.iter_mut().flatten())
            .chain(self.shell_r.iter_mut())
            .chain(std::iter::once(&mut self.shell_rr));
        for v in sums {
            *v *= keep;
        }

        for i in 0..3 {
            for j in 0..3 {
                self.turn_a[i][j] +=
                    step.weight * (0..3).map(|k| step.lhs[k][i] * step.lhs[k][j]).sum::<f64>();
            }
            self.turn_r[i] +=
                step.weight * (0..3).map(|k| step.lhs[k][i] * step.rhs[k]).sum::<f64>();
        }
        self.turn_rr += step.weight * dot(step.rhs, step.rhs);

        // Readings of a steady field lie on a sphere about the offset: with d the reading
        // and b the offset, 2 d·b + c = |d|², where c = radius² - |b|².
        let origin = *self.origin.get_or_insert(step.reading);
        let d = [0, 1, 2].map(|k| step.reading[k] - origin[k]);
        let row = [2.0 * d[0], 2.0 * d[1], 2.0 * d[2], 1.0];
        let rhs = dot(d, d);
        for i in 0..4 {
            for j in 0..4 {
                self.shell_a[i][j] += row[i] * row[j];
            }
            self.shell_r[i] += row[i] * rhs;
        }
        self.shell_rr += rhs * rhs;
    }

    /// The offset that fits the turning best, and how well everything fits it.
    fn estimate(&self) -> Option<MagEstimate> {
        let inverse = invert(self.turn_a)?;
        let offset = [0, 1, 2].map(|i| dot(inverse[i], self.turn_r));
        let trace = inverse[0][0] + inverse[1][1] + inverse[2][2];
        if trace.is_nan() || trace <= 0.0 {
            return None;
        }
        // Never more than the smallest eigenvalue of `turn_a`, and at least a third of it.
        self.judge(offset, 1.0 / trace)
    }

    /// How well the readings fit `offset`.
    fn judge(&self, offset: [f64; 3], turning: f64) -> Option<MagEstimate> {
        let origin = self.origin?;
        let count = self.shell_a[3][3];
        if count < MagCalibrator::MIN_READINGS {
            return None;
        }
        let b = [0, 1, 2].map(|k| offset[k] - origin[k]);
        let c = (self.shell_r[3] - (0..3).map(|j| self.shell_a[3][j] * b[j]).sum::<f64>()) / count;
        let radius2 = c + dot(b, b);
        if radius2.is_nan() || radius2 <= 0.0 {
            return None;
        }
        // Sum of (|d - b|² - radius²)² over the readings, from the sums alone. A small
        // change dr in strength changes |d - b|² by 2 radius dr.
        let x = [b[0], b[1], b[2], c];
        let off_sphere = residual(&self.shell_a, &self.shell_r, self.shell_rr, x);
        let spread = (off_sphere / count).sqrt() / (2.0 * radius2);

        // What is left of the turning comparisons, against what they would leave if the
        // field were not turning with the controller at all.
        let unexplained = residual(&self.turn_a, &self.turn_r, self.turn_rr, offset);
        let turned = (self.turn_a[0][0] + self.turn_a[1][1] + self.turn_a[2][2]) / 2.0;
        let mismatch = (unexplained / (turned * radius2)).sqrt();

        Some(MagEstimate {
            offset: offset.map(|v| v as f32),
            field: radius2.sqrt() as f32,
            turning: turning as f32,
            spread: spread as f32,
            mismatch: mismatch as f32,
        })
    }
}

/// Sum of squared errors of the least-squares problem `a x = r` at `x`, given the sum of
/// squared right-hand sides. Never negative.
fn residual<const N: usize>(a: &[[f64; N]; N], r: &[f64; N], rr: f64, x: [f64; N]) -> f64 {
    let mut sum = rr;
    for i in 0..N {
        sum -= 2.0 * x[i] * r[i];
        for j in 0..N {
            sum += x[i] * a[i][j] * x[j];
        }
    }
    sum.max(0.0)
}

fn dot<const N: usize>(a: [f64; N], b: [f64; N]) -> f64 {
    a.iter().zip(b).map(|(a, b)| a * b).sum()
}

/// Inverse of a symmetric 3×3 matrix, or `None` if it has none worth using.
fn invert(m: [[f64; 3]; 3]) -> Option<[[f64; 3]; 3]> {
    let cofactor = |i: usize, j: usize| {
        let (r0, r1) = ((i + 1) % 3, (i + 2) % 3);
        let (c0, c1) = ((j + 1) % 3, (j + 2) % 3);
        m[r0][c0] * m[r1][c1] - m[r0][c1] * m[r1][c0]
    };
    let det = (0..3).map(|j| m[0][j] * cofactor(0, j)).sum::<f64>();
    let scale = m[0][0] + m[1][1] + m[2][2];
    if det.is_nan() || det <= 1e-12 * scale * scale * scale {
        return None;
    }
    let mut inverse = [[0.0; 3]; 3];
    for (i, row) in inverse.iter_mut().enumerate() {
        for (j, v) in row.iter_mut().enumerate() {
            *v = cofactor(j, i) / det;
        }
    }
    Some(inverse)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::orientation::Euler;
    use crate::protocol::ImuSample;
    use crate::sim::Simulator;

    const OFFSET: [f32; 3] = [-230.0, 180.0, -80.0];

    /// A hand-held controller with the faults of a real one.
    #[derive(Clone, Copy)]
    struct Hand {
        /// Seconds it lies still before it is picked up.
        rest: f32,
        /// Size of the motion; 1 is the simulator's.
        reach: f32,
        /// Adds sensor noise and a gyroscope bias.
        noisy: bool,
        /// Sensitivity of each magnetometer axis.
        sensitivity: [f32; 3],
        /// Reports this magnetometer axis with the wrong sign.
        mirrored: Option<usize>,
    }

    const STEADY: Hand = Hand {
        rest: 0.0,
        reach: 1.0,
        noisy: true,
        sensitivity: [1.0; 3],
        mirrored: None,
    };

    struct Noise(u64);
    impl Noise {
        fn uniform(&mut self) -> f32 {
            self.0 = self
                .0
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            ((self.0 >> 40) as f32 + 0.5) / (1u64 << 24) as f32
        }
        fn gauss(&mut self) -> f32 {
            (-2.0 * self.uniform().ln()).sqrt() * (std::f32::consts::TAU * self.uniform()).cos()
        }
    }

    fn pose(t: f32, reach: f32) -> (Euler, Euler) {
        (
            Euler {
                yaw: reach * 0.9 * (0.5 * t).sin(),
                pitch: reach * 0.5 * (0.8 * t).sin() + 0.15,
                roll: reach * 0.6 * (1.1 * t).sin(),
            },
            Euler {
                yaw: reach * 0.45 * (0.5 * t).cos(),
                pitch: reach * 0.4 * (0.8 * t).cos(),
                roll: reach * 0.66 * (1.1 * t).cos(),
            },
        )
    }

    /// Packets from `hand`, quantized as the controller's are.
    fn packets(hand: Hand) -> impl Iterator<Item = Packet> {
        let mut noise = Noise(7);
        let mut index = 0u32;
        std::iter::repeat_with(move || {
            let mut samples = [ImuSample::default(); 3];
            let mut t = 0.0;
            for sample in &mut samples {
                t = index as f32 * SAMPLE_INTERVAL_US as f32 * 1e-6 - hand.rest;
                let (angle, mut rate) = pose(t.max(0.0), hand.reach);
                if t < 0.0 {
                    rate = Euler::default();
                }
                let (sp, cp) = angle.pitch.sin_cos();
                let (sr, cr) = angle.roll.sin_cos();
                let mut gyro = [
                    -sr * cp * rate.yaw + cr * rate.pitch,
                    sp * rate.yaw + rate.roll,
                    cr * cp * rate.yaw + sr * rate.pitch,
                ];
                if hand.noisy {
                    // The bias and noise measured on a real controller lying still.
                    for (g, bias) in gyro.iter_mut().zip([-0.032, 0.039, -0.012]) {
                        *g += bias + 0.011 * noise.gauss();
                    }
                }
                *sample = ImuSample {
                    timestamp_us: 1_000_000 + index * SAMPLE_INTERVAL_US,
                    accel: Quat::from_euler(angle)
                        .conjugate()
                        .rotate([0.0, 0.0, 9.80665]),
                    gyro,
                };
                index += 1;
            }
            let field = Quat::from_euler(pose(t.max(0.0), hand.reach).0)
                .conjugate()
                .rotate(Simulator::FIELD);
            let mut mag = [0, 1, 2].map(|k| field[k] * hand.sensitivity[k] + OFFSET[k]);
            if hand.noisy {
                mag = mag.map(|v| v + 0.5 * noise.gauss());
            }
            if let Some(axis) = hand.mirrored {
                mag[axis] = -mag[axis];
            }
            let packet = Packet {
                samples,
                mag,
                ..Packet::default()
            };
            Packet::parse(&packet.encode()).unwrap()
        })
    }

    fn error(calibration: MagCalibration, truth: [f32; 3]) -> f32 {
        (0..3)
            .map(|k| (calibration.offset[k] - truth[k]).powi(2))
            .sum::<f32>()
            .sqrt()
    }

    const UNEVEN: [f32; 3] = [0.90, 1.08, 1.03];

    /// Feeds `seconds` of `hand` and returns the calibrator.
    fn learn(hand: Hand, seconds: f32) -> MagCalibrator {
        let mut calibrator = MagCalibrator::new();
        for packet in packets(hand).take((seconds * 68.7) as usize) {
            calibrator.update(&packet);
        }
        calibrator
    }

    #[test]
    fn learns_the_offset_in_a_few_seconds() {
        let early = learn(STEADY, 6.0).calibration().expect("six seconds");
        assert!(error(early, OFFSET) < 3.0, "{early:?}");

        let late = learn(STEADY, 30.0).calibration().expect("thirty seconds");
        assert!(error(late, OFFSET) < 1.0, "{late:?}");
        let field = Simulator::FIELD.iter().map(|v| v * v).sum::<f32>().sqrt();
        assert!((late.field - field).abs() < 1.0, "{late:?}");
        assert!(late.fits([0, 1, 2].map(|k| OFFSET[k] + Simulator::FIELD[k])));
    }

    #[test]
    fn learns_nothing_at_rest() {
        let still = Hand {
            reach: 0.0,
            ..STEADY
        };
        let calibrator = learn(still, 30.0);
        assert_eq!(calibrator.calibration(), None);
        assert_eq!(calibrator.progress(), 0.0);
    }

    #[test]
    fn small_motion_takes_longer() {
        // Gentle motion only tells once the gyroscope's bias is known, so it lies still first.
        let small = Hand {
            rest: 2.0,
            reach: 0.4,
            ..STEADY
        };
        let early = learn(small, 8.0);
        assert_eq!(early.calibration(), None);
        assert!(early.progress() > 0.1 && early.progress() < 1.0);
        let late = learn(small, 40.0).calibration().expect("forty seconds");
        assert!(error(late, OFFSET) < 3.0, "{late:?}");
    }

    #[test]
    fn uneven_axes_cost_a_few_microtesla() {
        for reach in [0.4, 1.0, 2.0] {
            let hand = Hand {
                rest: 2.0,
                reach,
                sensitivity: UNEVEN,
                ..STEADY
            };
            let calibration = learn(hand, 40.0).calibration().expect("forty seconds");
            assert!(error(calibration, OFFSET) < 7.0, "{reach}: {calibration:?}");
        }
    }

    /// Mirroring an axis leaves turns about that axis looking right, so a motion that is
    /// mostly about it can pass for a while. Nearly all of the time it does not.
    #[test]
    fn a_mirrored_axis_is_almost_never_accepted() {
        let (mut accepted, mut total) = (0, 0);
        for axis in 0..3 {
            for reach in [0.4, 1.0, 2.0] {
                for start in [0, 700, 1400] {
                    let hand = Hand {
                        reach,
                        mirrored: Some(axis),
                        ..STEADY
                    };
                    let mut calibrator = MagCalibrator::new();
                    for packet in packets(hand).skip(start).take(69 * 60) {
                        calibrator.update(&packet);
                        accepted += calibrator.calibration().is_some() as u32;
                        total += 1;
                    }
                    assert_eq!(calibrator.progress(), 1.0);
                }
            }
        }
        assert!(accepted * 50 < total, "accepted {accepted} of {total}");
    }

    #[test]
    fn lost_packets_do_no_harm() {
        let mut calibrator = MagCalibrator::new();
        for (i, packet) in packets(STEADY).take(69 * 30).enumerate() {
            // A second of silence every five.
            if i % 345 < 276 {
                calibrator.update(&packet);
            }
        }
        let calibration = calibrator.calibration().expect("thirty seconds");
        assert!(error(calibration, OFFSET) < 1.5, "{calibration:?}");
    }

    #[test]
    fn an_empty_reading_is_no_reading() {
        let mut calibrator = MagCalibrator::new();
        for (i, mut packet) in packets(STEADY).take(69 * 12).enumerate() {
            // The magnetometer drops out for three packets in every ten.
            if i % 10 < 3 {
                packet.mag = [0.0; 3];
            }
            calibrator.update(&packet);
        }
        let calibration = calibrator.calibration().expect("twelve seconds");
        assert!(error(calibration, OFFSET) < 1.5, "{calibration:?}");
    }

    #[test]
    fn readings_are_not_compared_across_a_long_run_of_empty_ones() {
        let mut calibrator = MagCalibrator::new();
        for (i, mut packet) in packets(STEADY).take(69 * 4 + 1).enumerate() {
            // Nothing from the magnetometer during the third second.
            if (69 * 2..69 * 3).contains(&i) {
                packet.mag = [0.0; 3];
            }
            calibrator.update(&packet);
            if i == 69 * 3 {
                assert_eq!(calibrator.window.len(), 1);
            }
        }
        assert_eq!(calibrator.window.len(), 70);
    }

    #[test]
    fn an_interruption_keeps_what_was_learned() {
        let mut calibrator = learn(STEADY, 10.0);
        let learned = calibrator.calibration();
        assert!(learned.is_some());
        calibrator.interrupted();
        assert!(calibrator.window.is_empty() && calibrator.last_sample.is_none());
        assert_eq!(calibrator.calibration(), learned);
    }

    #[test]
    fn a_magnet_in_the_room_is_left_out() {
        let mut calibrator = MagCalibrator::new();
        for (i, mut packet) in packets(STEADY).take(69 * 40).enumerate() {
            if (69 * 15..69 * 20).contains(&i) {
                // Its field has a direction in the room, so the controller sees it turn.
                let t = packet.samples[2].timestamp_us as f32 * 1e-6 - 1.0;
                let extra = Quat::from_euler(pose(t, STEADY.reach).0)
                    .conjugate()
                    .rotate([60.0, 20.0, 30.0]);
                packet.mag = [0, 1, 2].map(|k| packet.mag[k] + extra[k]);
            }
            calibrator.update(&packet);
            if i > 69 * 6 {
                let calibration = calibrator.calibration().expect("kept through the magnet");
                assert!(error(calibration, OFFSET) < 3.0, "{i}: {calibration:?}");
            }
        }
    }

    #[test]
    fn starting_again_keeps_the_gyroscope_bias() {
        let rested = Hand {
            rest: 2.0,
            ..STEADY
        };
        let mut calibrator = learn(rested, 10.0);
        let bias = calibrator.bias.known();
        assert!(bias.is_some() && calibrator.calibration().is_some());

        calibrator.misfit = MagCalibrator::MAX_MISFIT_S + 1.0;
        calibrator.judge();
        assert_eq!(calibrator.calibration(), None);
        assert_eq!(calibrator.bias.known(), bias);
    }

    #[test]
    fn a_changed_offset_is_learned_again() {
        let shift = [40.0, -30.0, 25.0];
        let moved = [0, 1, 2].map(|k| OFFSET[k] + shift[k]);
        let mut calibrator = MagCalibrator::new();
        let mut relearned_at = None;
        for (i, mut packet) in packets(STEADY).take(69 * 60).enumerate() {
            if i >= 69 * 20 {
                packet.mag = [0, 1, 2].map(|k| packet.mag[k] + shift[k]);
                if let Some(calibration) = calibrator.calibration() {
                    if error(calibration, moved) < 3.0 {
                        relearned_at.get_or_insert(i as f32 / 68.7);
                    }
                }
            }
            calibrator.update(&packet);
        }
        let at = relearned_at.expect("learned the new offset");
        // The change comes at 20 s.
        assert!(at < 35.0, "took until {at} s");
        let calibration = calibrator.calibration().expect("still calibrated");
        assert!(error(calibration, moved) < 1.5, "{calibration:?}");
    }
}
