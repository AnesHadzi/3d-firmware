// The CLI sources are compiled into the `scanner` executable only; the test binary links scanner_core. This file
// compiles the command implementations (everything in src/cli except main.cpp) into the test binary so the
// run_* functions and the signal helper can be tested without main. Their anonymous-namespace helpers must not
// share names (a clash shows up as a compile error here).
#include "cli/cli_util.cpp"
#include "cli/cmd_calibrate.cpp"
#include "cli/cmd_capture.cpp"
#include "cli/cmd_fit_plane.cpp"
#include "cli/cmd_off.cpp"
#include "cli/cmd_profile.cpp"
#include "cli/cmd_move.cpp"
#include "cli/cmd_tilt.cpp"
#include "cli/cmd_pose.cpp"
#include "cli/cmd_scan.cpp"
#include "cli/cmd_scan_pose.cpp"
#include "cli/cmd_serve.cpp"
#include "cli/cmd_servo.cpp"
#include "cli/cmd_session.cpp"
#include "cli/cmd_snapshot.cpp"
#include "cli/cmd_status.cpp"
#include "cli/hardware.cpp"
#include "cli/hw_lock.cpp"
#include "cli/servo.cpp"
#include "cli/signals.cpp"
