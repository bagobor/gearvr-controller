# How the controller talks

The Samsung Gear VR Controller (model ET-YO324) speaks Bluetooth LE with its own protocol.
This page describes it as the library in this repository uses it: how to find the
controller, the commands it takes and the packet it sends.

## Finding it

| | |
|---|---|
| Advertised name | `Gear VR Controller(XXXX)` |
| Service | `4f63756c-7573-2054-6872-65656d6f7465` |
| Data (notify) | `c8c51726-81bc-483b-a052-f7a14ea3d281` |
| Commands (write) | `c8c51726-81bc-483b-a052-f7a14ea3d282` |
| Battery | standard battery service, `0x2A19` |

## Commands

Commands are two bytes, written to the command characteristic:

| Bytes | Meaning |
|---|---|
| `01 00` | Start sending data ("sensor mode") |
| `00 00` | Stop sending data |
| `04 00` | Keep-alive |
| `08 00` | "VR mode". It does not work from a computer, so nothing here uses it |

## The data packet

In sensor mode the controller sends a 60-byte packet about 69 times a second. Values are
little-endian.

| Bytes | Content |
|---|---|
| 0–15 | Motion sample 1: `u32` time in µs, then accelerometer x y z and gyroscope x y z as `i16` |
| 16–31 | Motion sample 2, same layout, about 4850 µs later |
| 32–47 | Motion sample 3 |
| 48–53 | Magnetometer x y z as `i16`; its y and z axes point the other way (see below) |
| 54–56 | Touchpad: two 10-bit numbers, x then y, 0–315; both 0 means not touched |
| 57 | Temperature |
| 58 | Buttons: 1 trigger, 2 home, 4 back, 8 touchpad click, 16 volume up, 32 volume down. 64 is set while nothing is pressed |
| 59 | Unknown |

## Units and axes

Scale factors: accelerometer × 9.80665 / 2048 gives m/s², gyroscope × 0.017453292 / 14.285
gives rad/s, magnetometer × 0.06 gives µT.

The magnetometer's y and z axes point opposite to the accelerometer's and gyroscope's, so
the library negates them to give all three sensors one set of axes. This comes from
recordings of one controller turned by hand: only with this arrangement does the field come
out as the Earth's, about 45 µT pointing down at about 60° where it was measured, and turn
the way the gyroscope says.

The magnetometer reading is the surrounding field plus an offset from the controller's own
parts. In the one packet captured so far the reading is about 300 µT, several times the
Earth's field, so the offset has to be removed before the reading says anything about
heading. The library's `MagCalibrator` learns it while the controller is in use.

The time is the controller's own clock. It counts in steps of 25 µs and starts again from
zero at 0x19000000 µs, which is every seven minutes.

For the first ten or so packets after connecting the magnetometer reading is all zeros:
no reading yet, not a field of zero.

The gyroscope does not read zero at rest. On the one controller measured it read
(-1.8, 2.3, -0.7) °/s lying on a table, creeping by about 0.1 °/s over five minutes as it
warmed up, with noise of about 0.6 °/s per sample. The library learns this bias whenever the
controller lies still for a second; held in a hand it is not still enough.

Axes: x points right, y points forward out of the tip, z points up out of the touchpad face.

The axis directions match other open implementations and a captured packet, but have not
been checked by eye against the real controller.

## Where this comes from

The protocol was worked out by others. This description leans on
[jsyang/gearvr-controller-webbluetooth](https://github.com/jsyang/gearvr-controller-webbluetooth)
and [uutzinger/gearVRC](https://github.com/uutzinger/gearVRC), and on a packet captured
from a real controller, which the library's tests decode.
