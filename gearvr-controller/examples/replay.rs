//! Runs a recording of a real controller through the orientation filter and the
//! magnetometer calibration, and prints once a second what they made of it.
//!
//! ```sh
//! cargo run -p gearvr-controller --example replay -- packets.csv
//! ```
//!
//! The recording is the CSV the graphical demo's `--record` writes: one packet per line,
//! as time, gyroscope and accelerometer for each of its three samples, then the
//! magnetometer.

use std::error::Error;
use std::fs;

use gearvr_controller::{ImuSample, Orientation, Packet};

fn main() -> Result<(), Box<dyn Error>> {
    let path = std::env::args().nth(1).ok_or("usage: replay FILE.csv")?;
    let mut orientation = Orientation::new();
    orientation.use_magnetometer(true);

    let mut packets = 0u32;
    for line in fs::read_to_string(&path)?.lines().skip(1) {
        // A recording that was cut short ends in half a line; leave such lines out.
        let Ok(values) = (line.split(',').map(str::parse)).collect::<Result<Vec<f64>, _>>() else {
            continue;
        };
        if values.len() != 24 {
            continue;
        }
        let sample = |n: usize| ImuSample {
            timestamp_us: values[7 * n] as u32,
            gyro: [1, 2, 3].map(|k| values[7 * n + k] as f32),
            accel: [4, 5, 6].map(|k| values[7 * n + k] as f32),
        };
        orientation.update(&Packet {
            samples: [0, 1, 2].map(sample),
            mag: [21, 22, 23].map(|k| values[k] as f32),
            ..Packet::default()
        });
        packets += 1;
        // A controller sends about 69 packets a second.
        if packets.is_multiple_of(69) {
            println!("{:5} s  {}", packets / 69, summary(&orientation));
        }
    }
    println!("{packets} packets  {}", summary(&orientation));
    Ok(())
}

fn summary(orientation: &Orientation) -> String {
    let angles = orientation.euler();
    let mut line = format!(
        "yaw {:4.0} pitch {:4.0} roll {:4.0} deg",
        angles.yaw.to_degrees(),
        angles.pitch.to_degrees(),
        angles.roll.to_degrees()
    );
    line += &match orientation.gyro_bias() {
        Some(bias) => {
            let [x, y, z] = bias.map(f32::to_degrees);
            format!(" | gyro bias ({x:.2}, {y:.2}, {z:.2}) deg/s")
        }
        None => " | gyro bias unknown".to_string(),
    };
    let Some(calibrator) = orientation.mag_calibrator() else {
        return line;
    };
    line += &format!(" | learned {:3.0}%", calibrator.progress() * 100.0);
    if let Some(fit) = calibrator.estimate() {
        let [x, y, z] = fit.offset;
        line += &format!(
            " | best fit: offset ({x:.0}, {y:.0}, {z:.0}) uT, field {:.0} uT, turning {:.2}, \
             spread {:.3}, mismatch {:.3}",
            fit.field, fit.turning, fit.spread, fit.mismatch
        );
    }
    if orientation.heading_held() {
        line += " | heading held";
    }
    line
}
