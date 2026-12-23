# mac_adb: the PC's keyboard and mouse on the Power Mac 6500's ADB port

An Arduino Uno (ATmega328P, 5 V) poses as an Apple Extended Keyboard and an Apple mouse on the Mac's ADB port.
The PC sends the key and mouse events over the Uno's USB serial port. Together with `hdmi_osrx` and
`designs/hdmi_rx/host/hdmi_view.py`, which already show the Mac's screen on the PC, the PC becomes the Mac's
console: click the picture, then type and move the mouse.

Status of the Uno version (2026-12-19; the Zynq version is the one in use, see below): the protocol simulation (491 checks) and the PC-side tests pass, and the bench test (adapter
Uno against a Mega 2560 as host tester) passes 22 of 22 checks. On the Power Mac 6500 the Uno was hot-plugged
into the spare ADB socket of the Mac's keyboard (pin 1 to D8, pin 4 to GND) with the Mac running. Driven from
the command line, it drew a smiley face in Fractal Design Painter and typed a line of text with the text tool,
watched through hdmi_view's snapshots. The Uno saw 16085 commands and sent 171 keyboard and 980 mouse replies,
with no collision, late reply or lost edge. Not tried with the Uno: a Mac start-up with the adapter on the bus (address
resolution next to the real keyboard and mouse, handler 3), PSW, the browser capture mode of hdmi_view with a real
pointer lock, and the right click on the Mac.

Mouse motion goes through the Mac's own acceleration, which looks at the counts per poll of both axes together.
At most one count on one axis per poll (about 12 ms) is linear and repeatable: 1.63 (x) and 1.78 (y) screen
pixels per count at the mouse settings of that Mac, a loop of 80 x 60 counts closing within 2 pixels. Diagonal or faster
moves are accelerated. Scripts that must hit a point pin the cursor in the top-left corner first (a large move
up and left) and move from there (2026-12-19: a 160-stroke line drawing in Painter, 170 s, landed where planned).

## Wiring

ADB is a 5 V open-collector line with a 470 ohm pull-up inside the Mac. The Uno's pins are 5 V, so they connect
straight to it. The firmware only ever pulls a line low or lets it go; it never drives it high.

| ADB pin (mini-DIN 4) | Signal | Uno |
|---|---|---|
| 1 | data | D8 |
| 2 | PSW (power key / power-on) | D4 (optional, see below) |
| 3 | +5 V from the Mac | **not connected** |
| 4 | GND | GND |

Looking into the Mac's socket with the flat key at the bottom: top row 4 (left) and 3 (right), bottom row 2 (left)
and 1 (right). A cable's plug is the mirror image. With the Mac switched off, pin 1 to pin 3 reads about 470 ohm.
Check every wire of a cut cable with a meter. Many S-Video cables join pins 1 and 2; on ADB that holds the power key
down.

Rules:
- Hot plugging: Apple warns against it (on older Macs a pin touching the wrong one blew a soldered-in fuse); the
  6500's ADB fuse resets itself and the Mac's keyboard and mouse work again after re-plugging, because a
  re-plugged device comes back at its default address, which the Mac keeps polling. Plug straight and calmly;
  what a device was switched to (handler 3, a moved address) is lost until the next start of the Mac.
- Keep the Uno powered (USB from the PC) whenever it is connected to the Mac: connect USB first, ADB second. An
  unpowered ATmega would be fed through its input protection from the Mac's pull-up.
- Do not connect pin 3 to anything, and add no pull-up to the Uno's 5 V.
- PSW: before wiring D4, measure pin 2 against pin 4 with the Mac in standby and running. The keyboard's power key
  pulls it to GND, and so would the Uno. Everything except switching the Mac on works without it.
- Classic Mac OS looks for ADB devices only at start-up. Plug the Uno into the PC and start `hdmi_view.py --adb`
  (or anything else that opens the port) first, then switch the Mac on.

## The same adapter inside the Zynq (`--adb fpga`)

The ACZ7015 that already carries the Mac's picture to the PC can also carry the keyboard and mouse back, so the Uno
is not needed. `fw/adb_zynq.c` is the Uno program's platform part rewritten for the Cortex-A9 (`adb_dec.c` and
`adb_dev.c` are the same files); it runs in `designs/osrx_boot`, next to the HDMI receiver `designs/hdmi_osrx` in
the PL. Events come over the network port that sends the video: UDP command 16, repeated until answered.

    PC --UDP--> hdmi_eth.v --FIFO--> adb_bridge.v --EMIO GPIO--> adb_zynq.c --EMIO--> adb_bridge.v --> MOSFET --> ADB

Every channel needs a level shifter: the FPGA pins are 3.3 V, ADB is 5 V. One N-channel MOSFET per line (BSS138 or
another one that conducts well at 3 V; the Mac's 470 ohm puts about 11 mA through it):

| MOSFET | connect to |
|---|---|
| gate | 3.3 V (GPIO0 pin 29) |
| source | FPGA side: GPIO0 pin 31 (data), pin 32 (PSW, optional); 10 k to 3.3 V is good, the FPGA's own pull-up does |
| drain | ADB pin 1 (data), ADB pin 2 (PSW); no pull-up needed on the Mac |

GND (GPIO0 pin 30) goes to ADB pin 4; ADB pin 3 stays open. With source and drain swapped the body diode puts about
4.4 V on the FPGA: before connecting the Mac, pin 31 must read 3.3 V with the 5 V side pulled up. Not suitable:
TXB / TXS "auto-direction" shifters (they cannot sink 11 mA) and push-pull buffers such as the 74LVC245. No other design
that drives GPIO0 may be loaded while the adapter hangs there.

With the bitstream of `designs/hdmi_osrx` and the program of `designs/osrx_boot` running (see the main README):

    python mac_adb/host/adb_link.py --port fpga status
    python designs/hdmi_rx/host/hdmi_view.py --every 2 --median 5 --adb fpga

What keeps the Mac's bus safe: `adb_bridge.v` pulls a line only while the program writes a key word, and lets go of a
low longer than 400 us by itself, so a program that hangs cannot block the bus. The PC may be several programs at once
(the viewer and `adb_link.py --port fpga`): the adapter keeps up to four sessions apart, carries a repeated frame out
once, and releases everything when a program that pressed something is silent for 1.5 s. After a network outage the PC
side sends "release all" first, because a release may have been lost in it.

Bench, 2026-12-21, over JTAG, two discrete MOSFETs, the Mega 2560 as the Mac (D48 / D22 on the drains, no Mac
pull-up): `adb_bench.py --adapter fpga --tester COM19` 22 of 22, bit lows 35 / 65-70 us, stop-to-start 166-235 us,
service request 263-265 us; a frame is answered in 0.6 ms on average (0.8 at most), longest gap between two looks at
the line 2 us.

On the Power Mac 6500, same day, over JTAG: the data MOSFET on the bus next to the Mac's keyboard and mouse, video
running at 37 frames per second: mouse motion and a key arrive, 974 mouse replies in 12 s of continuous motion
without a collision, late reply or bad packet. Then written to the QSPI flash and booted from there: the adapter
served the running Mac at once. PSW was reported to work too (not measured).

## Build, test, upload

```
python mac_adb/build.py build        # both firmwares -> mac_adb/out/*.hex (AVR compiler of the Arduino IDE)
python mac_adb/build.py test         # protocol simulation (MSVC) + PC-side test
python mac_adb/build.py ports        # Uno-type serial ports
python mac_adb/build.py upload adb_uno --port COM5
```

`upload adb_tester --port COM6` programs a second Uno as an ADB host for the bench test.

## Bench test with a second board (no Mac needed)

Only the adapter Uno goes to the Mac. For the bench test a second board plays the Mac: another Uno (`upload
adb_tester`) or an Arduino Mega 2560 (`upload adb_tester_mega`, stk500v2 bootloader).

| Adapter Uno | Tester Uno | Tester Mega 2560 |
|---|---|---|
| D8 (ADB data) | D8 | D48 |
| D4 (PSW) | D4 | D22 |
| GND | GND | GND |

Optional: 1 k from the data line to 5 V, about the Mac's pull-up. Without it, the internal pull-ups hold the line.
Then run:

```
python mac_adb/host/adb_bench.py --adapter COM5 --tester COM6
```

It resets the bus and checks the replies to Talk R3/R0/R2 and their timing (stop-to-start, bit low times),
handler and address changes, the service request, the LEDs, PSW, 40 key taps in order, and a large mouse move
delivered whole.

## Use

```
python designs/hdmi_rx/host/hdmi_view.py --every 2 --median 5 --adb
```

Open http://localhost:8641/ and click the picture: the mouse pointer is captured and keys go to the Mac. Esc, or
leaving the window, ends the capture and releases every key. "full screen control" also captures Esc and the
Windows keys (hold Esc to leave).

- The PC's Alt keys are Command and the Windows keys Option (`--adb-alt option` swaps them). Insert is Help;
  PrintScreen, Scroll Lock and Pause are F13, F14 and F15.
- A right click is sent as Control + click (contextual menu).
- The "mouse speed" slider on the page sets ADB counts per PC mouse pixel (default 1/8, remembered by the
  browser; on a 4K screen the PC mouse produces many pixels). The Mac adds its own acceleration on top.
  `--mouse-scale` multiplies the slider's value.
- "power on Mac" pulls PSW for 0.5 s (needs D4 wired). "power key" taps the Power key: the shut-down dialog.

Without the viewer, `python mac_adb/host/adb_link.py status | type "text" | key Enter | move 10 0 | click |
power-on | power-key | monitor` does the same from the command line. If the Uno drops off USB for a moment
(it re-enumerates, for example when another board on the same hub is unplugged), `adb_link` opens the port
again by itself. The Uno then restarts with its defaults, and the Mac may be left thinking the button is still
down: a click ends that.

## The Mac's VGA output through the oscilloscope (`host/vga_scope.py`)

For a video mode that no converter takes, or to see what the card really sends: the DSCope M454 records the VGA signal
without gaps, `host/vga_decode.py` makes pictures of it, and the viewer's page shows them with keyboard and mouse.

    python mac_adb/host/vga_scope.py                 then http://localhost:8642/   (Ctrl+C stops it)
    python mac_adb/host/vga_scope.py --probe-only    only what is connected where

- Wiring: horizontal and vertical sync (VGA pins 13, 14) to digital or analog inputs, red, green, blue (1, 2, 3) to analog
  inputs in ascending order, or green alone; grounds to 5..8. The program finds out which is which. Without the syncs the
  black gaps between lines and frames are used.
- It needs to know no video mode: lines, pixels per line, picture size and levels are measured. 50 MSa/s for three colours is
  about one sample per pixel; the pictures come from several frames, each sampled at another phase.
- Run on 2026-12-22 with 640x400 at 105 Hz (832 x 435 total, 38.0 MHz) and 832x624 at 74.2 Hz (1152 x 667, 57.0 MHz): 27 to 37
  pictures per second, a few ms behind, and it followed every change of mode by itself, also through a restart.
- Scripts should talk to 127.0.0.1: `localhost` costs 2 s per request on Windows (IPv6 first).
- `test/test_vga.py` (part of `build.py test`) checks it on synthetic signals.

## What the adapter does on the bus

Its rules follow Apple's Guide to the Macintosh Family Hardware (ch. 8) and Technical Note HW01. MAME's adbhle model
(run against the real Cuda firmware) and QuokkADB (known to work on a 6500) were used as cross-checks.

- The keyboard sits at address 2 with handler 2 and switches to 3 (separate right-hand modifiers) when asked. The
  mouse sits at address 3 with handler 1 and accepts 2. Talk R3 reports a random address nibble. Listen R3 $FE moves
  a device only if its last Talk R3 reply went out without a collision; $00 also sets SRQ enable. So the Mac's own
  ADB keyboard and mouse can stay on the bus alongside it.
- A device with data asks for service by stretching the stop bit of a command not addressed to it to 260 us. It
  replies 160..240 us (random) after a command and backs off on any collision.
- Keys are queued, two per Talk R0. The Power key goes out alone as 7F7F / FFFF and also pulls PSW. Caps Lock is a
  locking key on ADB, so each press of the PC's Caps Lock toggles it. Mouse motion accumulates and is sent clamped
  to -64..63 per poll; the remainder carries over, and short clicks are queued.
- Watchdog: if the PC stops sending for 1.5 s while anything is held, everything is released. PSW is never held
  longer than 6 s.

Serial frames and the status fields are described in `fw/main_uno.c`. `adb_link.py status` shows the addresses and
handlers the Mac assigned, command and reply counters, service requests, collisions and lost edges.

Part of powermac-zynq, GPL-3.0 (see [../LICENSE](../LICENSE)).
