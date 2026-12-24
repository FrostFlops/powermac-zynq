# powermac-zynq

A Power Macintosh 6500/275 used from a PC. A Zynq-7015 board receives the Mac's picture (VGA card, then a VGA-to-HDMI converter, then HDMI), removes the echo of the HDMI cable at bit level, and sends the picture as UDP to a viewer that serves a browser page on the PC. The PC's keyboard and mouse go back through the board to the Mac's ADB port. The repository also holds an Arduino Uno version of the ADB adapter and a viewer of the Mac's VGA output through a DSCope M454 oscilloscope.

```
 Power Mac 6500                         ACZ7015 (Zynq-7015)                         PC
 +-----------+      +-----------+       +----------------------------+
 | VGA card  |-VGA->| VGA to    |-HDMI->| J7: sample, echo canceller,|--UDP video-->  hdmi_view.py
 |           |      | HDMI      |       |     TMDS decoder           |                     |
 |           |      +-----------+       |                            |                browser page
 | ADB port  |<------ two N-MOSFETs ----| PS program: ADB adapter    |<--UDP keys, mouse---+
 +-----------+                          +----------------------------+
                                          J5: 800x480 panel (optional)
```

![A drawing on the Mac as received and as corrected in the FPGA](docs/before_after.png)

*Single frames, no averaging, from an earlier stage: 832x624 mode and a longer cable.*

## Status and limits

This is a setup that works on one bench: one Mac, one converter, one board, one HDMI cable. The pixel errors below were measured on 2026-12-22 with build 800CCD82 of the private repository this one was cut from, the frame counts on 2026-12-24 with build B1E72A9C (the present sources).

- Mac video mode: 800x600 at 75 Hz (74.3 Hz measured), TMDS clock 49.01 MHz, HDMI mode.
- Wrong pixels per single frame, against the median of 29 frames of a still picture: 0.22 / 0.02 / 0.01 % (red / green / blue). The viewer's noise filter (a median over the last frames) removes errors that change from frame to frame.
- 74 frames per second reach the PC (576 Mbit/s), in 32 seconds 2382 of 2383 complete. The browser page showed 73.7 per second with the median of 5 frames (2026-12-23). When other programs keep all cores of the PC busy, it loses packets.
- 2 lines in 931 frames came one pixel short. Before the correction of 2026-12-23 it was about one in three frames, with red one pixel late in that line: the receiver had also measured the alignment of its three lanes at the data islands, whose preambles this cable damages.
- The chip runs at about 88 to 90 °C without a heat sink. The PS program of `osrx_boot` switches the receiver off above 100 °C and on again below 85 °C. Nothing guards the chip when that program is not running.
- The weights of the echo canceller fit one TMDS clock (49.01 MHz, this card's 800x600 at 75 Hz) and one cable. Another video mode or another cable needs new captures and new training. More than 1/32 away from that clock the canceller stays off.
- TMDS clocks of 25 to 75 MHz only.
- No audio (HDMI data islands are recognised and skipped). No EDID and no hot-plug detect: the source has to send without seeing a sink.
- Pixels arrive on the PC as RGB565.
- The cause of the echo is inferred, not measured: J7 was built as an output, so the pairs run on unterminated behind the resistors at the socket.

## Hardware

- ACZ7015 board ([www.corecourse.cn](http://www.corecourse.cn)). HDMI goes into J7 (HDMI_2), the PC hangs on the PL Ethernet port with a gigabit link, and the 800x480 panel on J5 is optional. For schematics and board documents see the vendor.
- For ADB: two N-channel MOSFETs as level shifters between the 3.3 V of the FPGA and the 5 V of the bus, or an Arduino Uno instead. Wiring and safety notes: [mac_adb/README.md](mac_adb/README.md).

Connecting home-made hardware to old computers can damage them or the board; you do it at your own risk.

## Building

This repository holds the sources of the design, not a build system: set up a project in Vivado / Vitis yourself. It was built with version 2025.1.

FPGA design (top module `hdmi_osrx`):

- RTL: everything in `designs/hdmi_osrx/rtl`, `designs/hdmi_rx/rtl` and `designs/eth_udp/rtl`. Include directory: `designs/hdmi_rx/rtl`.
- IP: source the three scripts in `designs/hdmi_osrx/ip` and `designs/eth_udp/ip` with `ip_dir` set to a folder of your choice.
- Constraints, in this order: `hdmi_rx/xdc/j7.xdc` (it defines the board clock), `eth_udp/xdc/rgmii.xdc`, `hdmi_osrx/xdc/hdmi_osrx.xdc`.
- The design fills about 77 % of the slice LUTs and meets timing narrowly; `phys_opt_design` before and after routing helped.

Program on the ARM core (bare metal, standalone BSP), which serves the ADB bus and watches the chip temperature: `designs/osrx_boot/src/*.c` with `adb_zynq.c`, `adb_dec.c` and `adb_dev.c` from `mac_adb/fw`, both folders as include paths, `-O2`. It needs a PS7 configuration for the board with UART1 and, to start from it, the QSPI flash. The bitstream and the program belong together. The picture works without the program, ADB and the over-temperature switch do not.

## Running

```
python designs/hdmi_rx/host/hdmi_view.py --every 1 --median 5 --adb fpga
```

and open http://localhost:8641/. `--every 1` sends every frame (`--every 2`, every other one, halves the load on network and PC), `--median 5` starts the page with the per-pixel median of the last five frames, `--adb fpga` uses the adapter in the Zynq (leave it out for the picture only). The page has a menu for the number of frames (off, 3 to 15; it remembers the choice) and computes the median on the graphics card, so the browser needs WebGL 2. Click the picture to give the Mac the keyboard and mouse. Python 3; `numpy` for the median in `/snapshot.png`, training and the tests, `pyserial` for the serial port of the Uno.

The FPGA is at 192.168.1.50, UDP port 5000, netmask 255.255.255.0, and takes commands only from its own subnet: parameters in `designs/hdmi_rx/rtl/hdmi_eth.v`, and `--fpga` in the viewer. It sends to whichever program asked last, so run one viewer at a time.

## How the correction works

It works on the bits, before the TMDS decoder. It is not an image filter.

The receiver samples each TMDS pair at 2.4 GS/s and follows every edge of the TMDS clock. Then:

- `tmds_eq` decides every bit again from its own samples and its neighbours: two layers of a one-dimensional convolution 34 bits wide (31 earlier bits, the bit itself, 2 later), stored in 6-input tables.
- `tmds_net`, a small neural network of 8 neurons, also in tables, decides the two least certain bits of every word once more from the raw samples around them.
- `tmds_list` runs a Viterbi search over the running disparity of the DVI encoder, choosing among a few candidates for each word.
- `tmds_eq_auto` switches the canceller off when the clock is not the one it was trained for, and per lane where it does not help.

The modules are in `designs/hdmi_rx/rtl`.

### Training your own weights

Export captures of the ILA in `hdmi_osrx` as CSV from Vivado's hardware manager while the design runs, in the video mode and with the cable you will use, then:

```
python designs/hdmi_rx/rtl/gen_tmds_eq.py capture1.csv capture2.csv ...            train and report only
python designs/hdmi_rx/rtl/gen_tmds_eq.py --write capture1.csv capture2.csv ...    also write the tables
python designs/hdmi_rx/sim/gen_samples.py                                          test vectors for the new tables
```

and build the design again. Training took about 5 to 8 minutes for 32 to 54 captures and about 6 GB of memory for 40.

The training captures are not included, because they are recordings of a private screen. The weights (`tmds_eq_tables.vh`) are. The test vectors come from a synthetic signal (`gen_samples.py`). The generator and the testbenches are set up for the clock of the tables in the repository; with tables for another clock they need the new period as well.

## Repository layout

| Path | Contents |
|---|---|
| `designs/hdmi_osrx` | top level of the FPGA design: sampler, panel, temperature sensor, ADB bridge |
| `designs/hdmi_rx` | TMDS receiver, echo canceller, training script, video over UDP, PC viewer |
| `designs/eth_udp` | gigabit Ethernet |
| `designs/osrx_boot` | program on the ARM core: ADB, temperature guard |
| `mac_adb` | ADB adapter firmware (Uno and Zynq), PC side, VGA viewer, tests |

## Tests

`python mac_adb/build.py test` checks the ADB protocol, the Zynq program in simulated time, the PC side and the VGA decoder on the PC (needs the Visual Studio C++ compiler).

Self-checking testbenches for a Verilog simulator with the Xilinx libraries; each prints `ACZ_TB_PASS`:

| Top | Sources besides the testbench |
|---|---|
| `tb_osrx` | `hdmi_osrx/sim/*.v`, `hdmi_rx/sim/tb_tmds_eq.v`, the RTL; the `.mem` files of `hdmi_rx/sim` in the working directory; include directories `hdmi_rx/rtl` and `hdmi_rx/sim` |
| `tb_tmds_core` | `tmds_align.v`, `tmds_decode.v`, `tmds_core.v`, `tmds_list.v`, `tmds_least.v`, `vid_measure.v` |
| `tb_adb_bridge` | `eth_udp/rtl`, `cdc_bundle.v`, `vid_capture.v`, `hdmi_eth.v`, `adb_bridge.v`, `vid_watch.v` |

## Oscilloscope viewer

For a video mode no converter takes, or to see what the card really sends, `mac_adb/host/vga_scope.py` records the Mac's VGA signal with a DSCope M454 and shows it in the browser at http://localhost:8642/. It needs the [openm454](https://github.com/FrostFlops/openm454) project (`--scope-dir` if it is not installed as a module). Wiring is described in [mac_adb/README.md](mac_adb/README.md).

## License

GPL-3.0, see [LICENSE](LICENSE). Apple, Macintosh, AMD, Xilinx, Zynq, Vivado and other names are trademarks of their owners. This project is not affiliated with or endorsed by Apple, AMD / Xilinx or the board vendor.
