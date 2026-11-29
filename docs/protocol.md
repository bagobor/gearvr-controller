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
| 48–53 | Magnetometer as `i16`, stored in y, x, z order |
| 54–56 | Touchpad: two 10-bit numbers, x then y, 0–315; both 0 means not touched |
| 57 | Temperature |
| 58 | Buttons: 1 trigger, 2 home, 4 back, 8 touchpad click, 16 volume up, 32 volume down. 64 is set while nothing is pressed |
| 59 | Unknown |

## Units and axes

Scale factors: accelerometer × 9.80665 / 2048 gives m/s², gyroscope × 0.017453292 / 14.285
gives rad/s, magnetometer × 0.06 gives µT.

Axes: x points right, y points forward out of the tip, z points up out of the touchpad face.

The axis directions match other open implementations and a captured packet, but have not
been checked by eye against the real controller.

## Where this comes from

The protocol was worked out by others. This description leans on
[jsyang/gearvr-controller-webbluetooth](https://github.com/jsyang/gearvr-controller-webbluetooth)
and [uutzinger/gearVRC](https://github.com/uutzinger/gearVRC), and on a packet captured
from a real controller, which the library's tests decode.
