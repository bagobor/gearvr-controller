# gearvr-controller

<!-- Pictures and links to files in this repository are written as full addresses, because
     crates.io shows this file from the library's folder and would resolve relative ones there. -->

Use a Samsung Gear VR Controller (model ET-YO324) from a computer. The controller speaks
Bluetooth LE with its own protocol, so no operating system treats it as a gamepad. This
repository reads it directly:

- **`gearvr-controller`** is a Rust library: packet decoding, orientation tracking, a
  simulated controller, and a Bluetooth connection that reconnects by itself.
- **`gearvr-demo`** is a terminal app built on the library. It shows the controller turning
  in 3D, the touchpad, the buttons and live sensor traces.
- **`gearvr-viewer`** is a graphical app built on the library, drawn with
  [wgpu](https://wgpu.rs). The controller turns in 3D and paints where you point it. It
  runs as a desktop window and, built for WebAssembly, in a web page.
- **`web/`** holds two browser pages: a readout of the controller's sensors over Web
  Bluetooth, and the page the graphical app runs in.

**Try it in your browser**, with nothing to install:
[the graphical demo](https://bagobor.github.io/gearvr-controller/viewer.html) and
[the sensor readout](https://bagobor.github.io/gearvr-controller/). Both run a simulated
controller if you do not have one. Connecting a real one needs Chrome or Edge on a
computer.

![The terminal demo: a wireframe of the controller turning in 3D, the touchpad with a finger on it, the six buttons, and live traces of acceleration, rotation and magnetic field](https://raw.githubusercontent.com/bagobor/gearvr-controller/main/docs/terminal-demo.svg)

The terminal demo, here showing the built-in simulated controller. The picture is drawn
from the program's own output.

## What has been tested

- The browser demo has been used with a real controller, in Chrome on macOS.
- The Rust packet decoder is checked against a packet captured from that controller.
- The orientation filter, the simulator, the terminal view and the graphical demo's scene
  are covered by tests.
- **Holding the heading with the magnetometer works against the simulator only.**
  Recordings of a real controller come close since the magnetometer's axes were put right,
  but do not get as far as holding it. See "Things to know".
- Learning the gyroscope's bias is checked against a recording of that controller lying
  still: its heading then stays put where it used to turn 5° a minute.
- The graphical demo has been run on macOS with the simulated controller only: as a
  desktop window, and as a web page in Chrome. The web page's Bluetooth code is copied from
  the browser demo's, but that copy has not yet been run with a real controller.
- The Rust Bluetooth connection has found a real controller, connected and read it for
  five minutes, from the graphical demo on macOS. Reconnecting after the controller wakes
  has not been seen yet.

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

The top line says what the magnetometer is doing. For the first few seconds it reads
"learning compass" with a percentage, which rises as you turn the controller about; after
that it reads "heading held" and the heading stops drifting. `m` turns this off and on, to
compare.

On macOS the terminal you run this in needs the Bluetooth permission. macOS asks the first
time; you can also turn it on in System Settings → Privacy & Security → Bluetooth. On Linux
the program talks to BlueZ, which needs `libdbus-1-dev` and `pkg-config` to build.

## Run the graphical demo

![The graphical demo: a 3D model of the controller seen from behind, pointing a thin ray at a grid dome with five coloured brush strokes painted on it](https://raw.githubusercontent.com/bagobor/gearvr-controller/main/docs/viewer.png)

The controller sits inside a dome and you paint on it by pointing. Try it without a
controller:

```bash
cargo run --release -p gearvr-viewer -- --simulate
```

With a controller, press any button on it to wake it, then:

```bash
cargo run --release -p gearvr-viewer
```

| On the controller | |
|---|---|
| Trigger | Paint while held |
| Touchpad click | Next colour |
| Volume up, volume down | Bigger brush, smaller brush |
| Back, held for a moment | Wipe the drawing |
| Home | Make the direction it points the new "straight ahead" |

In the window, `r` recenters, `c` wipes the drawing, `m` turns the magnetometer off or on,
and `q` or Esc quits. The window's title shows the connection, the battery, the brush and
what the magnetometer is doing: "learning compass" until the controller has been turned
about for a few seconds, then "heading held".

To follow a session afterwards, `--log FILE` writes the connection, the title and, once a
second, the heading and what has been learned about the magnetometer. `--record FILE` saves
every packet's sensor readings as CSV. The Bluetooth permission note above
applies here too.

### In a web page

The same app builds for the browser. It draws with WebGPU, which current Chrome, Edge and
Safari have. Open it at <https://bagobor.github.io/gearvr-controller/viewer.html>.

The page starts with the simulated controller. **Connect controller** switches to a real
one; that needs Web Bluetooth, so Chrome or Edge on a computer. The page's JavaScript holds
the Bluetooth connection and hands each packet to the Rust code, which is the same scene
the desktop window shows.

## Run the browser demo

Open <https://bagobor.github.io/gearvr-controller/> and choose **Connect controller**, or
**Run simulation** to see it without one. Connecting needs Web Bluetooth, so Chrome or Edge
on a computer.

To build and serve either page from your own copy, see
[Run the web pages from your own copy](https://github.com/bagobor/gearvr-controller/blob/main/docs/development.md#run-the-web-pages-from-your-own-copy).

## Use the library

```toml
[dependencies]
gearvr-controller = "0.1"
tokio = { version = "1", features = ["macros", "rt"] }
```

The crate is on [crates.io](https://crates.io/crates/gearvr-controller) and its
documentation is on [docs.rs](https://docs.rs/gearvr-controller). To follow `main` instead
of a release, depend on the repository:
`gearvr-controller = { git = "https://github.com/bagobor/gearvr-controller" }`.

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

Call `orientation.use_magnetometer(true)` once to keep the heading from drifting. Nothing
else changes: `update` then also learns the magnetometer's offset from the packets, which
takes a few seconds of the controller being turned about, and holds the heading from there.

Decoding and orientation tracking have no dependencies. To use them with your own Bluetooth
code, or on a platform btleplug does not cover, turn the default feature off:

```toml
gearvr-controller = { version = "0.1", default-features = false }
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

Without the feature the crate also builds for WebAssembly. `Event`, the type the Bluetooth
connection reports with, stays available, so another transport can report the same way.
The graphical demo's web page does exactly that.

The controller's protocol (the Bluetooth service, the commands and the layout of the
60-byte data packet) is described in
[How the controller talks](https://github.com/bagobor/gearvr-controller/blob/main/docs/protocol.md).
How the library is put together, and how data gets from the controller to your program,
is drawn in
[Architecture](https://github.com/bagobor/gearvr-controller/blob/main/docs/architecture.md).

## Things to know

- **It falls asleep.** Left still for a few minutes (five, the one time it was measured),
  the controller drops the connection.
  The keep-alive command does not prevent this. Press any button to wake it; the library
  and both demos reconnect by themselves.
- **One connection at a time.** If a phone, a browser tab or another program holds the
  controller, nothing else will find it.
- **Heading drifts unless the magnetometer is turned on.** Pitch and roll are anchored by
  gravity. The heading is anchored only by the magnetometer, and only once
  `Orientation::use_magnetometer` is on and the library has learned the magnetometer's
  offset, which takes a few seconds of turning the controller about. Both demos
  turn it on, and `m` turns it off again. The sensor readout page has its own filter in
  JavaScript and does not use the magnetometer, so there the heading wanders slowly;
  recenter when it matters.
- **The gyroscope reads a few degrees per second at rest.** The one measured read 3 °/s.
  `Orientation::update` learns that bias whenever the controller lies still for a second,
  on a table for instance, and takes it off; `Orientation::gyro_bias` shows it. A hand does
  not hold it still enough: in the recordings of a held controller the bias was never
  learned. So a controller picked up before it connects keeps turning its heading by itself
  until it is next put down, and gentle motion may not be enough for the magnetometer's
  offset to be learned.
- **The magnetometer part has not yet held the heading on a real controller.** It passes
  against the simulator. Recordings of one real controller, turned by hand at a desk, on
  the floor and in the air, led to two corrections: the gyroscope's resting bias (above),
  and the magnetometer's axes, two of which point opposite to the other sensors' and were
  read the wrong way round before. With both, the recordings give the Earth's field at its
  real strength, about 45 µT pointing down at about 60°, and the same offset each time.
  They still fit less well than the library asks before it trusts an offset: its mismatch
  figure comes out at 0.23 at best where the limit is 0.2, so none of them reaches
  "heading held". All of them were fast, or made at a desk where the field is several
  times the Earth's. A slow recording in open air has not been made since the axes were
  corrected. To run a recording through the library:
  `cargo run -p gearvr-controller --example replay -- FILE`. Only the offset is corrected,
  not each axis's own sensitivity, which costs a few degrees of heading.
- **The model's handedness is assumed.** The axis directions the library uses match other
  open implementations and a captured packet, but have not been checked by eye against the
  real controller. If the picture turns the wrong way, that is where to look.

## Development

How to check a change, run the web pages from your own copy, redraw the pictures on this
page, and how the library and the demo pages get published is in
[Development](https://github.com/bagobor/gearvr-controller/blob/main/docs/development.md).

## Credits

The protocol was worked out by others. This project leans on
[jsyang/gearvr-controller-webbluetooth](https://github.com/jsyang/gearvr-controller-webbluetooth)
and [uutzinger/gearVRC](https://github.com/uutzinger/gearVRC).

## License

MIT. See [LICENSE](https://github.com/bagobor/gearvr-controller/blob/main/LICENSE).
