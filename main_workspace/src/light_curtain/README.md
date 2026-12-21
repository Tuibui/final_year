# Light curtain — ROS 2 Humble

`light_curtain` is the single project package for Keyence GL-R / GC-1000 and
the GL-V read through the ESP8266 IO-Link demo master.
It contains the messages, real Modbus driver, mock publisher, ROSbridge launch
files, and the optional local web monitor. It replaces `keyence_glr_msgs`,
`keyence_glr_driver`, and `keyence_glr_bringup`.

The camera remains in `hand_detect`; the systems do not combine decisions.
ROSbridge and the native C# GUI remain separate processes.

## Run on Jetson

After sourcing ROS 2 Humble and the workspace in the terminal:

```bash
ros2 launch light_curtain desktop_monitor.launch.py
```

This starts the real GC-1000 driver and ROSbridge on port 9090. Open the GUI
from the Jetson desktop in a second terminal:

```bash
cd ~/kosen/main_workspace/tools/LightCurtainMonitor
./run.sh
```

The default parameter file is
`~/kosen/runtime/light_curtain/config/gc_modbus.local.yaml` when present,
otherwise the packaged `config/gc_modbus.yaml`. Logs stay under
`~/kosen/runtime/light_curtain/logs`. The existing node name
`keyence_glr_driver` is retained so machine-local YAML files continue to work.

If the driver is already running, use `start_driver:=false`. If ROSbridge is
already running, reuse it rather than starting a second bridge on port 9090.
Stop old launch sessions with Ctrl+C before starting the new package.

For the driver alone, without ROSbridge or any GUI:

```bash
ros2 launch light_curtain driver.launch.py
```

The optional web monitor is `monitor.launch.py`; it starts ROSbridge and the
HTTP server on port 8000. Add `start_driver:=true` if the driver is stopped.
`demo.launch.py` uses explicitly synthetic data by default; `mock.launch.py`
starts only the synthetic publisher.

## Build and migration

Build on Jetson, not on the Jazzy development computer:

```bash
source /opt/ros/humble/setup.bash
cd ~/kosen/main_workspace
colcon build --packages-select light_curtain
source install/local_setup.bash
```

When migrating an existing workspace, move the old three package directories
out of `src`, `build`, and `install` before building. Keep any backup outside
the workspace under `~/kosen/runtime/light_curtain/`. Open a fresh terminal
and source Humble plus the updated workspace after the migration.

The updated C# GUI and web monitor subscribe to
`light_curtain/msg/CurtainStatus`. Existing clients that hard-code
`keyence_glr_msgs/msg/CurtainStatus` must change their message type and restart.
The `/gl_r/status` topic and message fields are unchanged.

## Network and beam data

The wired configuration observed on 2026-10-22 is:

| Device | Jetson interface / address | Device address |
| --- | --- | --- |
| GC-1000 | `eno1`, `192.168.0.100/24`, profile `gc1000` | `192.168.0.10:502` |
| Hikvision camera | `eth1`, `192.168.1.100/24`, profile `kosen_ip` | `192.168.1.64:554` |

Both profiles use `ipv4.never-default` so Wi-Fi can carry SSH and internet.
Use actual device addresses if wiring or addressing changes.

The real driver polls GC-Link Port A at 20 Hz, reading holding registers
970–973 for 52 beams. Each raw bit is inverted: 1 means clear on the controller;
`BeamStatus.blocked` is true for a blocked beam. No writes are issued.
Synchronous reads use a 0.2-second timeout and a 1-second reconnect delay.
The requested polling rate is not guaranteed while the controller is unavailable.
Current and older pymodbus device-ID keyword forms are supported.

Messages use best-effort sensor-data QoS. Each beam's `health` is 0=OK,
1=STALE, or 2=FAULT; unavailable data does not establish a clear beam.
OSSD A/B, lockout, and muted are not read from this register block, so their
default false values are not measured states.

```bash
ros2 topic echo /gl_r/status --qos-reliability best_effort
```

Port B / `/gl_r_y/status` is reserved for future work; the current real driver
reads Port A only. The GUI shows Y as unavailable until a publisher exists.
Beam-to-shelf-cell mapping is done by `shelf_mapper` (below). There is no
camera/light-curtain fusion.

## GL-V via ESP8266 IO-Link master

`glv_esp_driver` (node `keyence_glv_driver`) reads the ESP8266 running
`io_link_custom/Demo_Rev3/glv_iolink_operate` over USB serial (115200) and
publishes `light_curtain/msg/CurtainStatus` on `/gl_v/status` at 20 Hz:
40 beams, index 0 = beam 1 at the cable end, `blocked` true for a blocked beam.
`ossd_a` and `ossd_b` both carry the GL-V "OSSD monitor output" PDin bit.

```bash
ros2 launch light_curtain glv.launch.py            # GL-V only
ros2 launch light_curtain desktop_monitor.launch.py   # GL-R + GL-V + ROSbridge
ros2 launch light_curtain desktop_monitor.launch.py start_glv:=false
ros2 topic echo /gl_v/status --qos-reliability best_effort
```

The default port is
`/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_A5069RR4-if00-port0`
(launch argument `serial_port`). The user must be in group `dialout`, and no
other program (Serial Monitor, `tools/glv_esp/glv_esp_reader.py`) may hold the
port. The ESP repeats an unchanged beam line once per second, so beams become
`HEALTH_STALE` after 1.5 s without a line, and `HEALTH_FAULT` while the ESP
reports `[OP] STOP` or the port cannot be opened. Opening the port resets the
ESP; data starts after about 2 s.

The firmware sets GL-V Index 101 (Process Data Type) to 1 (Type2, one bit per
beam). This is a demo interface, not a safety function: never use these
values in place of the GL-V OSSD outputs.

## Shelf cell localization and one-hand picking (`shelf_mapper`)

`shelf_mapper` subscribes to `/gl_r/status` (X, rows) and `/gl_v/status`
(Y, columns) on a 5 × 4 shelf (5 rows, 4 columns across) and publishes `light_curtain/msg/ShelfHands` on `/shelf/hands`:
confirmed hands as `HandCell` (row 1 = top, col 1 = left, as drawn by the GUI,
plus the blocked beam span), `candidates`, `ambiguous`, `multiple_hands`, and the measured
`y_minus_x_delay_s`. It starts with `desktop_monitor.launch.py`
(`start_mapper:=false` to skip). Parameters are in `config/shelf_mapper.yaml`:
grid size, beam orientation, optional cell edges in beam units for
calibration, and the timing values below.

The default `max_hands: 1` enforces one hand per pick. If either curtain
detects more than one blocked-beam group, `multiple_hands` becomes true and
both the cell monitor and pick status show `ERROR`. The mapper stops
confirming positions until both curtains are clear. A pick already recorded
for the hand still inside is replaced with an error for that visit.

A single hand is confirmed after the entry observation window
(`min_separation_s`, currently 150 ms) to allow the other beam groups to
arrive. Two hands whose shadows overlap into one group on both curtains
can produce the same inputs as a single hand.

### Optional two-hand mapping

The earlier two-hand mode is available with `max_hands: 2`.

Blocked beams on each curtain are grouped into hands (`max_gap` clear beams
allowed inside one group). One hand gives one X group and one Y group, so the
cell is unambiguous. Two hands in different rows and columns give two X groups
and two Y groups: the two real cells and two "ghost" cells on the other
diagonal fit the same beams. The mapper separates them by time:

1. Each group keeps the time it first appeared.
2. The X group and Y group that appeared together belong to the same hand, and
   that pairing is kept while both groups exist. When the second hand enters,
   only its new X and Y groups are left to pair.
3. If both hands enter within `min_separation_s` (150 ms) of each other, the
   order cannot be trusted. The result is `ambiguous` with all four candidate
   cells until one hand leaves; the GUI marks them with `?`.
4. A hand in the same row or column as another one produces a new group on one
   curtain only. The mapper waits `pair_window_s` (250 ms) for the other curtain
   before sharing the existing group.

Latency matters because the two curtains are read differently:

| Curtain | Path | Typical update |
| --- | --- | --- |
| GL-R | GC-1000 Modbus poll (`poll_hz`) | 20–50 ms |
| GL-V | ESP8266 IO-Link master, ~20 ms OPERATE rounds, USB serial | about 105 ms later than GL-R (measured) |

`glv_esp_driver` stamps each message when the ESP line arrives and publishes a
change at once. Because GL-V is the slower curtain, the mapper:

- waits `pair_window_s` + the measured delay + 3 × jitter for the GL-V group of
  a new hand before assuming it shares a column with another hand;
- moves a hand paired by sharing to its own column if that column then arrives;
- ignores the group left behind when a hand leaves GL-R first, so no ghost cell
  appears during the ~100 ms until GL-V also clears;
- pairs a hand that moved to a new row or column without waiting;
- raises the ordering threshold to 3 × the measured jitter when that exceeds
  `min_separation_s`. The mapper learns the average GL-V minus GL-R delay from
single-hand entries (median of the last 25) and corrects Y times before it
checks `pair_window_s`. The order within one curtain does not depend on that
delay. Hands entering closer together than the jitter of both paths (about
one poll period of each) stay ambiguous rather than being guessed.

## Latency measurement (`latency_probe`)

`latency_probe` starts with `desktop_monitor.launch.py` (`start_latency:=false`
to skip). The drivers publish `light_curtain/msg/AxisTiming` with each sample:

| Topic | `period_ms` | `read_ms` | `transport_ms` |
| --- | --- | --- | --- |
| `/gl_r/timing` | time between Modbus polls | Modbus read duration | 0 |
| `/gl_v/timing` | ESP IO-Link round period (`rt_us`) | age of the PD sample when printed (`age_us`) | USB serial time of the line |

`latency_probe` matches hand events: a curtain going from clear to blocked
(entry) or back (exit) on GL-R and GL-V within 0.5 s. Only the first hand in and
the last hand out count. It publishes `LatencyStats` on `/latency/stats` (2 Hz)
and writes CSV files to `~/kosen/runtime/light_curtain/latency/`:
`latency_<time>_events.csv` (kind, X time, Y time, Y−X ms) and
`latency_<time>_timing.csv` (every timing sample). Publish `std_msgs/Empty` on
`/latency/reset`, or press **Reset** in the GUI, to clear the statistics and
start new files.

The GUI's **Mode** button cycles CELLS → BEAMS → LATENCY.

To measure: put one hand through both curtains, hold about 1 s, take it out;
repeat 20 or more times. The per-axis pipeline is only the host side (waiting
for the next sample plus read and transfer). The hand events include each
curtain's own response time, so the difference between the two is the
device-side delay.

## Quantity picking sets

The default one-hand mode counts a reach only after the hand is withdrawn
and both healthy curtains are clear. Select Set 01–10 in the desktop monitor
and click **Start**, or publish `SET 01` on `/shelf/pick_list`. Each set mixes
large parts (one piece per reach) and small parts (all required pieces in
one reach). Pending cells are green and display the planned quantity for the
next reach. A cell turns off when its planned reaches are complete.

The ten reproducible random test sets below use the 5 × 4 shelf. Each set
has only two or three multi-piece cells; the other cells require one piece.
Each entry lists planned pieces / required reaches.

| Set | Cells (pieces / reaches) |
| --- | --- |
| 01 | R1C3 1/1, R2C4 4/1, R4C4 4/4, R5C4 3/1 |
| 02 | R1C1 4/1, R2C1 1/1, R2C2 4/4, R3C4 4/4, R5C1 1/1 |
| 03 | R2C1 1/1, R3C4 3/3, R4C1 3/1 |
| 04 | R3C2 1/1, R3C3 4/1, R4C2 4/4, R4C4 1/1, R5C2 1/1 |
| 05 | R1C3 1/1, R3C4 1/1, R4C1 4/1, R4C2 2/2, R5C3 2/2 |
| 06 | R1C2 5/1, R2C2 4/4, R3C3 1/1, R5C1 3/3, R5C2 1/1 |
| 07 | R1C1 1/1, R3C1 2/1, R5C3 3/3 |
| 08 | R1C1 5/1, R1C3 2/2, R3C1 1/1 |
| 09 | R2C2 1/1, R3C3 2/1, R5C1 2/2 |
| 10 | R1C4 1/1, R2C3 3/3, R2C4 2/1, R3C3 2/1 |

**PICKING** indicates a set with planned reaches still remaining. **OK** is
shown only when the entire set is complete. A renewed reach to a completed
cell is an extra-pick **ERROR**, and pressing **Finish** with remaining
reaches is a shortage **ERROR**. Missing reaches can still be completed.
The red alert clears about one second after the offending reach ends (or
after Finish for a shortage). Counts are preserved and error verdicts stay
in the visit history; the status then reflects the remaining planned reaches.
To start another set before the current one is complete, press Finish to
evaluate it first. Wrong cells, multiple hands, and uncertain localization
do not receive quantity credit.

The quantity is a planned quantity credited by the detected reach; these
curtains cannot measure whether an operator actually removed the instructed
number of pieces in that reach. The GUI shows the planned quantity and
reach progress.

## Manual pick list check (PICKING / OK / VERIFY / ERROR)

`shelf_mapper` also checks hands against a pick list. Publish the list as
`std_msgs/String` on `/shelf/pick_list` (`"R1C1, R1C3, R2C3"`; an empty string
clears it), or type it into the GUI's pick bar. The result is
`light_curtain/msg/PickStatus` on `/shelf/pick_status`.

The list is used only to detect errors. It never picks which diagonal of a
crossing is real, because that could turn a wrong pick into a "success". For
each visit (one hand, or two crossed hands) the mapper reports every set of
cells that fits the beams:

In the default one-hand mode, detecting multiple groups is an `ERROR`
regardless of the pick list. With a pick list active, the violation remains
in the pick history until a new pick list is submitted.

| Possible cell sets | Verdict |
| --- | --- |
| one confirmed set of cells with reaches remaining | `PICKING` until withdrawal, then quantity credited |
| none inside the remaining list | `ERROR`: every possibility includes a wrong or completed cell |
| more than one possible set, with at least one allowed | `VERIFY`: no quantity credited |

Example: list R1C1, R1C3, R2C3; hands enter R1C2 (wrong) and R2C3 together. The
options are R1C2+R2C3 and R1C3+R2C2. Neither fits the list, so the result is
`ERROR` at once.

Options also include every cell a beam group covers by at least
`min_overlap_beams` (2), not only the cell under its centre. This catches two
hands in neighbouring cells that block one continuous group, and a hand on a
cell boundary. A hand paired as "sharing a column" whose own column then appears
too late to be matched by time keeps both cells as options. In both cases one
option may be right and one wrong, so the result is `VERIFY`, never `OK`.

A crossing stays open until the hands leave. If one hand leaves at least
`exit_separation_s` (0.2 s) before the other, on both curtains, the hand that
left first on GL-R is matched with the one that left first on GL-V. That
resolves the crossing and gives a final `OK` or `ERROR`. If both leave together,
the visit stays `VERIFY` (check by eye). GL-V clears about 360 ms after GL-R
(measured), with about ±60 ms spread, so there is a small chance (about 1 %) that
two exits 0.2 s apart are swapped.
