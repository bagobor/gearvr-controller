# gearvr-controller

Use a Samsung Gear VR Controller (model ET-YO324) from a computer. The controller speaks
Bluetooth LE with its own protocol, so no operating system treats it as a gamepad. This
repository reads it directly:

- **`gearvr-controller`** is a Rust library: packet decoding, orientation tracking, a
  simulated controller, and a Bluetooth connection that reconnects by itself.
- **`gearvr-demo`** is a terminal app built on the library. It shows the controller turning
  in 3D, the touchpad, the buttons and live sensor traces.
- **`web/`** is a single-page browser demo that does the same over Web Bluetooth.

```text
 ● Connected to Simulated controller       battery 80%    25 °C    69 packets/s
┌ Orientation ─────────────────────┐┌ Touchpad ────────────┐┌ Buttons ─────────┐
│          ⠑⢆⡀                     ││       ⣀⡤⠴⠒⠒⠦⢤⣀       ││ ○ Trigger        │
│            ⣠⠴⣲⣦⣀                 ││     ⢠⠞⠁      ⠈⠳⡄     ││ ○ Touchpad click │
│            ⠹⣺⣴⢤⡀⡵⡀               ││    ⢠⠏          ⠹⡄    ││ ○ Back           │
│             ⠈⠫⡺⡙⠵⡑⢄              ││    ⢸            ⡇    ││ ○ Home           │
│               ⠈⠪⡢⣈⠢⡣⡀            ││    ⠘⣆          ⣰⠃    ││ ○ Volume up      │
│                 ⠈⠢⡑⡼⠊            ││     ⠘⢦⡀ ⣶⡶   ⢀⡴⠃     ││ ○ Volume down    │
│                   ⠈              ││       ⠉⠓⠲⠤⠤⠖⠚⠉       ││                  │
│ yaw  +51° pitch  +28° roll   -6° ││ x 131  y 264         ││                  │
└──────────────────────────────────┘└──────────────────────┘└──────────────────┘
┌ Acceleration m/s²  x y z┐┌ Rotation rad/s  x y z ─┐┌ Magnetic field µT  x y z┐
│20 │                     ││2 │                     ││50 │     ⣀⣀⣀⣀⣀⣀          │
│   │⠒⠒⠒⠦⠤⠤⠤⠤⠤⠤⠤⠤⠤⠤⠔⠂     ││  │⣀⣀⣀⣀⣀⣀               ││   │⣀⢀⡤⠞⠉⠁    ⠈⠉⠓⠲⢤⡀     │
│0  │⠒⠉⠉⠉⠁   ⢀⣀⣀⣀⡠⠤⠴⠂     ││0 │⠉⠉⠙⠒⠒⠈⠉⠉⠉⠓⠒⠒⠒⠒⠒⠂     ││0  │⠈⠉⠓⠲⠤⣄⣀⡀       ⡀     │
│   │    ⠈⠉⠉⠉⠉            ││  │           ⠈⠉⠉⠙⠂     ││   │       ⣀⣀⣀⠉⠉⠉⠉⠉      │
│-20│                     ││-2│                     ││-50│⠤⠤⠤⠔⠒⠋⠉⠁ ⠈⠉⠉⠓⠲⠤⠄     │
└─────────────────────────┘└────────────────────────┘└─────────────────────────┘
```

The terminal demo, here showing the built-in simulated controller.

## What has been tested

- The browser demo has been used with a real controller, in Chrome on macOS.
- The Rust packet decoder is checked against a packet captured from that controller.
- The orientation filter, the simulator and the terminal view are covered by tests.
- **The Rust Bluetooth connection has not yet been run against a real controller.** It
  compiles and follows the same steps as the browser demo. Treat it as untested until you
  have seen it connect.

## Run the terminal demo

You need [Rust](https://rustup.rs). No controller is needed to try it:

```bash
cargo run -p gearvr-demo -- --simulate
```

With a controller, press any button on it to wake it, then:

```bash
cargo run -p gearvr-demo
```

`q` quits. `r` makes the direction the controller points the new "straight ahead"; the Home
button on the controller does the same. Add `--plain` to print readings as lines of text
instead of the full-screen view.

On macOS the terminal you run this in needs the Bluetooth permission. macOS asks the first
time; you can also turn it on in System Settings → Privacy & Security → Bluetooth. On Linux
the program talks to BlueZ, which needs `libdbus-1-dev` and `pkg-config` to build.

## Run the browser demo

Web Bluetooth only works in Chrome or Edge, and only on `localhost` or HTTPS:

```bash
python3 -m http.server 8712 --bind 127.0.0.1 --directory web
```

Then open <http://localhost:8712> in Chrome and choose **Connect controller**, or **Run
simulation** to see it without one.

## Use the library

```toml
[dependencies]
gearvr-controller = { git = "https://github.com/bagobor/gearvr-controller" }
tokio = { version = "1", features = ["macros", "rt"] }
```

```rust
use gearvr_controller::{ble, Orientation};

#[tokio::main(flavor = "current_thread")]
async fn main() {
    let mut orientation = Orientation::new();
    let mut events = ble::events(); // finds the controller, reconnects when it sleeps

    while let Some(event) = events.recv().await {
        match event {
            ble::Event::Packet(packet) => {
                orientation.update(&packet);
                let e = orientation.euler();
                println!(
                    "yaw {:.0}°  touch {:?}  buttons {:?}",
                    e.yaw.to_degrees(),
                    packet.touch,
                    packet.buttons
                );
            }
            other => println!("{other:?}"),
        }
    }
}
```

`ble::Controller` gives direct control if you would rather manage the connection yourself.

Decoding and orientation tracking have no dependencies. To use them with your own Bluetooth
code, or on a platform btleplug does not cover, turn the default feature off:

```toml
gearvr-controller = { git = "https://github.com/bagobor/gearvr-controller", default-features = false }
```

```rust
use gearvr_controller::{Orientation, Packet};

fn on_notification(bytes: &[u8], orientation: &mut Orientation) {
    if let Ok(packet) = Packet::parse(bytes) {
        orientation.update(&packet);
    }
}
```

`sim::Simulator` produces the same bytes a controller sends, so you can build and test
without the hardware.

## How the controller talks

| | |
|---|---|
| Advertised name | `Gear VR Controller(XXXX)` |
| Service | `4f63756c-7573-2054-6872-65656d6f7465` |
| Data (notify) | `c8c51726-81bc-483b-a052-f7a14ea3d281` |
| Commands (write) | `c8c51726-81bc-483b-a052-f7a14ea3d282` |
| Battery | standard battery service, `0x2A19` |

Commands are two bytes:

| Bytes | Meaning |
|---|---|
| `01 00` | Start sending data ("sensor mode") |
| `00 00` | Stop sending data |
| `04 00` | Keep-alive |
| `08 00` | "VR mode". It does not work from a computer, so nothing here uses it |

In sensor mode the controller sends a 60-byte packet about 69 times a second. Values are
little-endian.

| Bytes | Content |
|---|---|
| 0–15 | Motion sample 1: `u32` time in µs, then accelerometer x y z and gyroscope x y z as `i16` |
| 16–31 | Motion sample 2, same layout, about 4850 µs later |
| 32–47 | Motion sample 3 |
| 48–53 | Magnetometer as `i16`, stored in y, x, z order |
| 54–56 | Touchpad: two 10-bit numbers, x then y, 0–315; both 0 means not touched |
| 57 | Temperature |
| 58 | Buttons: 1 trigger, 2 home, 4 back, 8 touchpad click, 16 volume up, 32 volume down. 64 is set while nothing is pressed |
| 59 | Unknown |

Scale factors: accelerometer × 9.80665 / 2048 gives m/s², gyroscope × 0.017453292 / 14.285
gives rad/s, magnetometer × 0.06 gives µT.

Axes: x points right, y points forward out of the tip, z points up out of the touchpad face.

## Things to know

- **It falls asleep.** Left still for about a minute, the controller drops the connection.
  The keep-alive command does not prevent this. Press any button to wake it; the library
  and both demos reconnect by themselves.
- **One connection at a time.** If a phone, a browser tab or another program holds the
  controller, nothing else will find it.
- **Heading drifts.** Pitch and roll are anchored by gravity, but nothing anchors the
  heading, so it wanders slowly. Recenter when it matters. The magnetometer could fix this
  but its readings are uncalibrated, so it is not used.
- **The model's handedness is assumed.** The axis directions above match other open
  implementations and a captured packet, but have not been checked by eye against the real
  controller. If the picture turns the wrong way, that is where to look.

## Development

```bash
cargo test --workspace
```

```bash
cargo clippy --workspace --all-targets -- -D warnings
```

## Credits

The protocol was worked out by others. This project leans on
[jsyang/gearvr-controller-webbluetooth](https://github.com/jsyang/gearvr-controller-webbluetooth)
and [uutzinger/gearVRC](https://github.com/uutzinger/gearVRC).

## License

MIT. See [LICENSE](LICENSE).
