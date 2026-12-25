# Stop-and-go turntable calibration (outline, not approved)

**Goal:** calibrate the turntable the same way a pose is measured: the disc stands still.

**Today:** the motor turns 380 deg at 10 deg/s, both cameras stream, one record per degree of turn.

## Proposed run
1. 75 stops, 4.8 deg apart (not 5 deg, so the dots land on new pixels at every stop).
2. At each stop: move, wait until the dots stop moving, take 5 frames, keep one record with the averaged dot centers.
3. Each stop finds the table again, using the angle of the previous stop to pick the quarter turn.
4. `finish()` stays as it is. It needs at least 60 records; 75 gives that.

Expected time: about 1 s per stop, so 75 to 90 s (today about 40 s). Not measured.

## Changes
- `cli/cmd_turntable_calib.cpp`: step loop with `MotorBoard::command("MOVE ...")` instead of one `send` and a stream.
- `turntable/turntable_calib.*`: `add()` takes a still stop (several frames) and returns one record.
- `turntable/tracker.*`: then remove what only a moving disc needs: speed prediction (`rigid_pow`, turn rate),
  the wider search after a lock, and `label_shifted` if no test still needs it.
- Tests: `test_calibrate.cpp` renders still stops; drop the moving-disc tracker tests that no longer apply.

## Decide first
- Hand-turned calibration (no motor board): drop it (recommended, simplest) or keep it by detecting
  that the disc stands still, as the pose measurement does.

## Check
Run old and new calibration on the same rig and camera calibration. Compare dot rms, ring radius and the
camera-fixed tilt of an empty-disc scan. Keep the new one only if it is at least as good.
