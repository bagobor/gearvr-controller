//! Learning the gyroscope's bias: what it reports while the controller is not turning.
//!
//! A real controller's gyroscope does not read zero at rest. The one this was measured on
//! read about 3 °/s, split over all three axes, and the figure crept as it warmed up. Left
//! in, that turns the heading by itself and makes the magnetometer's readings look as if
//! they do not turn the way the gyroscope says.
//!
//! The bias shows whenever the controller is not turning, and two things tell that it is
//! not: gravity and the magnetic field. Gravity moves in the controller's frame when it
//! tilts, and the field moves when it turns about the vertical. When neither moved over a
//! second, the gyroscope's average over that second is its bias. Lying on a table for a
//! second is enough. A hand is not steady enough: in recordings of a held controller the
//! bias was never learned, and the few seconds a hand held it nearly still were rightly
//! turned down, their averages being 1 °/s or more off. So a controller picked up before
//! it connects has no known bias until it is next put down.

use crate::protocol::{elapsed_us, Packet};

#[derive(Clone, Debug, Default)]
pub(crate) struct GyroBias {
    bias: Option<[f32; 3]>,
    /// Packets taken into the second being looked at.
    count: usize,
    /// Sum of the gyroscope's samples over that second.
    gyro: [f64; 3],
    /// Sums of the accelerometer and of the magnetometer over the second's first third.
    early: ([f64; 3], [f64; 3]),
    /// The same over its last third.
    late: ([f64; 3], [f64; 3]),
    last_sample: Option<u32>,
}

impl GyroBias {
    /// Packets in the second looked at, and in each of the thirds that are compared.
    const SECOND: usize = 69;
    const THIRD: usize = 23;
    /// Samples further apart than this (µs) mean packets were lost.
    const MAX_GAP_US: u32 = 100_000;
    /// No bias is this large (rad/s), so a sample above it means the controller is turning.
    const MAX_RATE: f32 = 0.2;
    /// Gravity (m/s²) and the magnetic field (µT) count as steady when their averages over
    /// the first and the last third differ by less than this on every axis. Each stands for
    /// a turn of about 1 °/s, well clear of both sensors' noise.
    const GRAVITY_STEADY: f64 = 0.1;
    const FIELD_STEADY: f64 = 0.3;

    /// The bias in rad/s, or `None` until the controller has been still for a second.
    pub(crate) fn known(&self) -> Option<[f32; 3]> {
        self.bias
    }

    /// The bias in rad/s, taken as zero while it is not known.
    pub(crate) fn get(&self) -> [f32; 3] {
        self.bias.unwrap_or_default()
    }

    /// Feeds one packet. Packets must arrive in order.
    pub(crate) fn update(&mut self, packet: &Packet) {
        let gap = match self.last_sample {
            Some(last) => elapsed_us(last, packet.samples[0].timestamp_us),
            None => 0,
        };
        self.last_sample = Some(packet.samples[2].timestamp_us);
        let fast = |rate: &f32| rate.abs() > GyroBias::MAX_RATE;
        let turning = packet.samples.iter().any(|s| s.gyro.iter().any(fast));
        // All zeros is no reading: the magnetometer sends that for a moment after waking.
        if gap > GyroBias::MAX_GAP_US || turning || packet.mag == [0.0; 3] {
            self.start_over();
            return;
        }

        let mut accel = [0.0; 3];
        for sample in &packet.samples {
            for k in 0..3 {
                self.gyro[k] += f64::from(sample.gyro[k]);
                accel[k] += f64::from(sample.accel[k]) / 3.0;
            }
        }
        let third = if self.count < GyroBias::THIRD {
            Some(&mut self.early)
        } else if self.count >= GyroBias::SECOND - GyroBias::THIRD {
            Some(&mut self.late)
        } else {
            None
        };
        if let Some((gravity, field)) = third {
            for k in 0..3 {
                gravity[k] += accel[k];
                field[k] += f64::from(packet.mag[k]);
            }
        }
        self.count += 1;
        if self.count < GyroBias::SECOND {
            return;
        }

        let moved = |early: [f64; 3], late: [f64; 3], limit: f64| {
            (0..3).any(|k| (late[k] - early[k]).abs() > limit * GyroBias::THIRD as f64)
        };
        if !moved(self.early.0, self.late.0, GyroBias::GRAVITY_STEADY)
            && !moved(self.early.1, self.late.1, GyroBias::FIELD_STEADY)
        {
            let seen = self
                .gyro
                .map(|sum| (sum / (3 * GyroBias::SECOND) as f64) as f32);
            // Halfway to the new figure, so one doubtful second cannot do much.
            self.bias = Some(match self.bias {
                Some(bias) => [0, 1, 2].map(|k| bias[k] + 0.5 * (seen[k] - bias[k])),
                None => seen,
            });
        }
        self.start_over();
    }

    /// The packets to come do not follow on from the ones before, as after a reconnect.
    /// The bias learned so far is kept.
    pub(crate) fn interrupted(&mut self) {
        self.start_over();
        self.last_sample = None;
    }

    /// Looks at a new second from the next packet on. The bias learned so far is kept.
    fn start_over(&mut self) {
        *self = GyroBias {
            bias: self.bias,
            last_sample: self.last_sample,
            ..GyroBias::default()
        };
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::protocol::{ImuSample, SAMPLE_INTERVAL_US};
    use crate::sim::Simulator;

    /// Two seconds from a real controller lying on a table, as the graphical demo's
    /// `--record` saved them.
    const STILL: &str = include_str!("../tests/data/still.csv");

    fn recorded(text: &str) -> Vec<Packet> {
        let numbers =
            |line: &str| -> Vec<f64> { line.split(',').map(|v| v.parse().unwrap()).collect() };
        text.lines()
            .skip(1)
            .map(numbers)
            .map(|v| {
                let sample = |n: usize| ImuSample {
                    timestamp_us: v[7 * n] as u32,
                    gyro: [1, 2, 3].map(|k| v[7 * n + k] as f32),
                    accel: [4, 5, 6].map(|k| v[7 * n + k] as f32),
                };
                Packet {
                    samples: [0, 1, 2].map(sample),
                    mag: [21, 22, 23].map(|k| v[k] as f32),
                    ..Packet::default()
                }
            })
            .collect()
    }

    #[test]
    fn a_real_controller_lying_still_shows_its_bias_within_a_second() {
        let packets = recorded(STILL);
        let mut bias = GyroBias::default();
        for packet in &packets[..GyroBias::SECOND - 1] {
            bias.update(packet);
        }
        assert_eq!(bias.known(), None);
        for packet in &packets[GyroBias::SECOND - 1..] {
            bias.update(packet);
        }
        // About 3 °/s in all, as measured over five minutes of the same recording.
        let learned = bias.known().expect("two seconds of lying still");
        for (learned, measured) in learned.iter().zip([-0.0329, 0.0408, -0.0128]) {
            assert!(
                (learned - measured).abs() < 0.002,
                "{learned} against {measured}"
            );
        }
    }

    #[test]
    fn a_controller_in_use_does_not_pass_for_a_still_one() {
        let mut controller = Simulator::new();
        let mut bias = GyroBias::default();
        while controller.elapsed() < 120.0 {
            bias.update(&controller.next_packet());
            // The simulated gyroscope has no bias, so anything learned is an error.
            let worst = bias.get().iter().fold(0.0f32, |a, b| a.max(b.abs()));
            assert!(worst < 0.01, "{worst} rad/s at {} s", controller.elapsed());
        }
    }

    #[test]
    fn a_slow_steady_turn_is_not_taken_for_bias() {
        // Turning about the vertical at 2 °/s: gravity stays put, the field does not.
        let rate = 2.0f32.to_radians();
        let mut bias = GyroBias::default();
        for i in 0..GyroBias::SECOND as u32 * 20 {
            let heading = rate * i as f32 * 3.0 * SAMPLE_INTERVAL_US as f32 * 1e-6;
            let sample = |n: u32| ImuSample {
                timestamp_us: (3 * i + n) * SAMPLE_INTERVAL_US,
                gyro: [0.0, 0.0, rate],
                accel: [0.0, 0.0, 9.80665],
            };
            bias.update(&Packet {
                samples: [0, 1, 2].map(sample),
                mag: [
                    158.0 + 20.0 * heading.cos(),
                    287.0 - 20.0 * heading.sin(),
                    110.0,
                ],
                ..Packet::default()
            });
        }
        assert_eq!(bias.known(), None);
    }

    #[test]
    fn the_bias_is_kept_while_the_controller_is_handled() {
        let mut bias = GyroBias::default();
        for packet in &recorded(STILL) {
            bias.update(packet);
        }
        let before = bias.known();
        let mut controller = Simulator::new();
        while controller.elapsed() < 30.0 {
            bias.update(&controller.next_packet());
        }
        assert_eq!(bias.known(), before);
    }
}
