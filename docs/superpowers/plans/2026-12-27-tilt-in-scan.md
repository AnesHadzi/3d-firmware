# Tilt in Scan Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: superpowers:executing-plans. Test first for every task.

**Goal:** After the level turn, a scan makes one more full turn for every tilt angle listed in `scanner.json`.

**Architecture:** Level turn as today. For each listed angle the arm tilts, the dots are measured **once**, and that
turn's poses are the measurement turned by the motor's steps about the *tilted* axis. No tilt-axis calibration: the
turntable is back at its start angle after every full turn, so the difference from station 1's pose is the tilt itself.

**Tech Stack:** C++20 (Pi), browser JS. No new dependencies, no Pico firmware change.

## Settings
```json
"motor": {
  "step_deg": 30,
  "scan_tilts_deg": [15, 30],
  "tilt_scan_cycles": 1
}
```
| Key | Default | Meaning |
|---|---|---|
| `step_deg` (exists) | 30 | pose angle; every turn, level or tilted, has `360 / step_deg` poses |
| `scan_tilts_deg` | `[]` (off) | one extra turn per angle, in this order; -45..45, not 0, at most 4; same sign as the web **Tilt** button |
| `tilt_scan_cycles` | 1 | laser sweep cycles per pose on tilted turns (the level turn keeps `io.servo_scan_cycles`, 3) |

## Global Constraints
- The arm is level when a scan starts (the home after every scan sees to that).
- Stop, failure or end of a scan: the arm goes home (already so).
- The **Dots** and **ICP** boxes stay in the UI.
- en-US in code and UI.

## Math
`first` = measured pose of station 1 (rig <- disc), `tilted` = measured pose at a tilt angle, turntable unmoved.
- the tilt in the rig frame: `D = tilted * first^-1`
- the axis moves with the arm: `axis_from_rig_tilted = axis_from_rig * D^-1`
- station k of that turn: `turned_pose(axis_from_rig_tilted, tilted, -k * step)`

## Review Focus
1. The arm does not move (gear play, stall): stop, do not record a level turn as tilted.
2. Dots out of view at a listed angle: stop with a message, the arm goes home. Seen so far: 31 deg.
3. The arm sags or settles during a turn: measure at the end of the turn and log the change; ICP corrects it.
4. Point limit reached: the finished turns must stay usable.
5. An object that slides on the tilted disc: nothing can detect it; the user fixes it to the disc.

## Tasks

### Task 1: Dots box with tilted stations
**Dots** on = the stored poses. **Dots** off = the motor angle, which turns about the level axis: apply it to level
stations only; a station whose disc tilt differs from station 1's by more than 3 deg keeps its stored pose.
- Modify: `web/align.js` (`motorTransforms`), `web/live.js`, `web/app.js` (no "dots != motor" mark on tilted stations).
- Test: `tests/web/align_check.mjs`: with Dots off, a tilted station stays where its pose puts it.

### Task 2: Axis of a tilted turn
- Modify: `src/turntable/rigid.{hpp,cpp}`: `Rigid tilted_axis(const Rigid& axis_from_rig, const Rigid& first, const Rigid& tilted);`
- Test: `tests/turntable/test_tilt_home.cpp`: tilt a disc 30 deg about a line 145 mm away, then turn it about the tilted
  axis; `tilted_axis` + `turned_pose` give the same pose.

### Task 3: Settings
- Modify: `src/common/config.{hpp,cpp}` (a number list, the limits above), `config/scanner.json`.
- Test: `tests/common/`: list read; 0, 50 and five angles refused; default empty.

### Task 4: The tilted turns
- Modify: `src/capture/scan_loop.{hpp,cpp}` (turns); `src/cli/cmd_scan.cpp`; `src/cli/cmd_tilt.cpp` (export the counted
  move); `src/cli/commands.hpp` (point limit 8M -> 16M).
- Sequence: level turn -> for each angle: tilt to it (counted, so home knows it; arrive from the same side) -> measure
  dots -> disc tilt within 3 deg of the angle, else fail -> all poses -> measure dots, log the change. Then end.
- Test: `tests/capture/test_scan_loop.cpp` (order of tilt, pose, scan, move; a failed tilt ends the scan);
  `tests/cli/test_cmd_tilt.cpp` (the move is counted).

### Task 5: Progress, docs, update
- `station: k/N` over all turns; `README.md`; version 0.2.96; all tests; `docker/build.sh update`.

### Task 6: Check on the hardware (user)
1. Empty disc, `[15]`: watch cable, clearance, and that the arm goes home.
2. A box fixed to the disc, `[30]`: both turns lie on each other in the processed view.

## Cost, estimated from the box scans at 30 deg steps
| Turns | Scan time | Points |
|---|---|---|
| level only | about 7 min | about 5M |
| + 1 tilt | about 10 min | about 7M |
| + 2 tilts | about 13 min | about 9M |

With `tilt_scan_cycles` 3, each tilted turn costs as much as the level one.
