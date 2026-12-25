# Turntable Motor from the Pi Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Scan does a full turn by itself (pose, sweep, turn 30°, repeat), Pose turns the disc one step, and the Pi keeps the board's firmware up to date.

**Architecture:** The Pi talks to the SKR Pico over USB serial with the existing line protocol. Before using it, the Pi updates the board's `main.py` when its version differs from the one in the app package. Pose and scan become functions that work on already-open cameras; `scanner scan` (the full scan, like the Scan button) opens the cameras once and loops pose, scan-pose, move. Today's `scan` becomes `scanner scan-pose`.

**Tech Stack:** C++20, termios, CLI11, GoogleTest, cpp-httplib, plain JS, MicroPython.

**Spec:** none separate; the decisions below (agreed in chat 2026-12-23) are the spec.

## Decisions
- The button stays **Scan** (turn now, tilt later). With the board connected it runs `scanner scan`; without it, `pose` then `scan-pose` until Stop.
- Cameras open once, at the start of `scanner scan`, and close at its end. No background camera service.
- `scanner pose`, `scanner scan-pose` and `scanner move` stay as commands and call the same functions.
- Pose button: turns the disc one step (30°). No measuring. A debug control for now.
- Resume button: removed from the page. The `/api/scan/resume` route and `scanner pose --hold` stay for debugging from a terminal.
- No other manual rotation in the page. No tilt. No homing.
- The Pi updates `main.py` automatically. MicroPython itself is still flashed once by hand.

## Global Constraints
- Ships as a normal app update: no new package dependencies (the updater refuses them), no new SD image.
- Missing config keys keep defaults; an existing `/etc/scanner/scanner.json` keeps working unchanged.
- Device `/dev/scanner-motor`, step 30°, sweep time `io.servo_sweep_period_s` (4 s).
- Step stays under 45° (the pose can only tell quarter turns apart below that).
- American English. Version 0.2.62.
- Build and test: `docker/build.sh test` in `firmware/scanner`. Commit only when the user asks.

## Review Focus
- Board unplugged or 12 V off in the middle of a turn: the job fails with a message, points so far are kept.
- Stop while the motor turns: the board gets `STOP` (sending is tested in Task 1; the signal path only on the scanner, Task 5).
- Power cut during a firmware update: the board still has the old `main.py` (write `main.new`, then rename; test in Task 2).
- Old board firmware without a version, or MicroPython with no `main.py`: the update still installs.
- A pose that fails at station 7 of 12: the turn ends there; pressing Scan starts over (it clears the old cloud).

---

### Task 1: Board link and `scanner move`

**Files:**
- Create: `src/io/motor_board.hpp`, `src/io/motor_board.cpp`, `src/cli/cmd_move.cpp`, `config/99-scanner-motor.rules`, `tests/support/fake_board.hpp`, `tests/io/test_motor_board.cpp`
- Modify: `src/common/config.hpp`, `src/common/config.cpp`, `config/scanner.json`, `src/cli/commands.hpp`, `src/cli/main.cpp`, `CMakeLists.txt`, `config/postinst`

**Interfaces (produces):**
- `struct MotorConfig { std::string device = "/dev/scanner-motor"; double step_deg = 30; std::string firmware = "/usr/share/scanner/pico/main.py"; };` as `Config::motor`; `load_config` rejects `step_deg <= 0` or `>= 45`.
- `class MotorBoard { explicit MotorBoard(const std::filesystem::path&); std::string command(const std::string& line, std::chrono::milliseconds timeout); void send(const std::string& line); };` `command` returns the text after `OK`; throws `HardwareError` on `ERR …`, timeout or a lost device.
- `int run_move(const Config&, double deg);`

- [ ] **Step 1: Fake board for tests** (`tests/support/fake_board.hpp`): a pty whose other end is a thread.

```cpp
#pragma once
#include <fcntl.h>
#include <poll.h>
#include <stdlib.h>
#include <unistd.h>
#include <atomic>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
struct FakeBoard {
  int fd;
  std::string path;
  std::function<std::string(const std::string&)> reply;   // one received line -> bytes to send back
  std::mutex mu;
  std::string received;
  std::atomic<bool> quit{false};
  std::thread th;
  explicit FakeBoard(std::function<std::string(const std::string&)> r) : reply(std::move(r)) {
    fd = posix_openpt(O_RDWR | O_NOCTTY);
    grantpt(fd); unlockpt(fd);
    path = ptsname(fd);
    th = std::thread([this] {
      std::string line;
      while (!quit) {
        pollfd p{fd, POLLIN, 0};
        if (poll(&p, 1, 20) <= 0) continue;
        char c;
        if (read(fd, &c, 1) != 1) { usleep(10000); continue; }   // nobody has the other end open
        { std::lock_guard<std::mutex> g(mu); received += c; }
        if (c != '\n') { line += c; continue; }
        const std::string out = reply(line);
        line.clear();
        if (!out.empty()) (void)!write(fd, out.data(), out.size());
      }
    });
  }
  ~FakeBoard() { quit = true; th.join(); close(fd); }
  std::string got() { std::lock_guard<std::mutex> g(mu); return received; }
};
```

- [ ] **Step 2: Failing tests** (`tests/io/test_motor_board.cpp`)

```cpp
#include <gtest/gtest.h>
#include "common/errors.hpp"
#include "io/motor_board.hpp"
#include "support/fake_board.hpp"
using namespace scanner;
using namespace std::chrono_literals;

TEST(MotorBoard, ReturnsTheTextAfterOk) {
  FakeBoard b([](const std::string&) { return "OK 30.000\r\n"; });
  MotorBoard m(b.path);
  EXPECT_EQ(m.command("MOVE 30", 2s), "30.000");
  EXPECT_NE(b.got().find("MOVE 30\n"), std::string::npos);
}
TEST(MotorBoard, ErrAndSilenceThrow) {
  FakeBoard err([](const std::string&) { return "ERR no answer from the TMC2209\r\n"; });
  EXPECT_THROW(MotorBoard(err.path).command("MOVE 30", 2s), HardwareError);
  FakeBoard mute([](const std::string&) { return std::string(); });
  EXPECT_THROW(MotorBoard(mute.path).command("PING", 200ms), HardwareError);
}
TEST(MotorBoard, MissingDeviceThrows) { EXPECT_THROW(MotorBoard("/dev/does-not-exist"), HardwareError); }
TEST(MotorBoard, SendDoesNotWaitForAReply) {
  FakeBoard b([](const std::string&) { return std::string(); });
  MotorBoard m(b.path);
  m.send("STOP");
  std::this_thread::sleep_for(100ms);
  EXPECT_NE(b.got().find("STOP\n"), std::string::npos);
}
```

- [ ] **Step 3:** `docker/build.sh test -R MotorBoard`. Expected: build fails, `io/motor_board.hpp` not found.

- [ ] **Step 4: Implement** `src/io/motor_board.{hpp,cpp}`

```cpp
#pragma once
#include <chrono>
#include <filesystem>
#include <string>
namespace scanner {
// The SKR Pico over USB serial: one line per command, one "OK ..." or "ERR ..." line per reply (pico/main.py).
class MotorBoard {
public:
  explicit MotorBoard(const std::filesystem::path& device);
  ~MotorBoard();
  MotorBoard(const MotorBoard&) = delete;
  MotorBoard& operator=(const MotorBoard&) = delete;
  std::string command(const std::string& line, std::chrono::milliseconds timeout);
  void send(const std::string& line);                 // no reply is read
  void write_bytes(const std::string& bytes);
  std::string read_until(const std::string& end, std::chrono::milliseconds timeout);   // includes `end`
private:
  int fd_ = -1;
  std::string buf_;
};
}  // namespace scanner
```

```cpp
#include "io/motor_board.hpp"
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>
#include <cerrno>
#include <cstring>
#include "common/errors.hpp"
namespace scanner {
MotorBoard::MotorBoard(const std::filesystem::path& device) {
  fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_CLOEXEC);
  if (fd_ < 0) throw HardwareError("motor board " + device.string() + ": " + std::strerror(errno) + " (is its USB cable connected?)");
  termios t{};
  if (tcgetattr(fd_, &t) == 0) {
    cfmakeraw(&t);
    cfsetspeed(&t, B115200);
    tcsetattr(fd_, TCSANOW, &t);
  }
  tcflush(fd_, TCIOFLUSH);
}
MotorBoard::~MotorBoard() { if (fd_ >= 0) ::close(fd_); }
void MotorBoard::write_bytes(const std::string& s) {
  for (size_t done = 0; done < s.size();) {
    const ssize_t n = ::write(fd_, s.data() + done, s.size() - done);
    if (n < 0 && errno == EINTR) continue;
    if (n <= 0) throw HardwareError("motor board: write failed (unplugged?)");
    done += size_t(n);
  }
}
std::string MotorBoard::read_until(const std::string& end, std::chrono::milliseconds timeout) {
  const auto t_end = std::chrono::steady_clock::now() + timeout;
  for (;;) {
    if (const size_t i = buf_.find(end); i != std::string::npos) {
      std::string out = buf_.substr(0, i + end.size());
      buf_.erase(0, i + end.size());
      return out;
    }
    const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(t_end - std::chrono::steady_clock::now()).count();
    if (left <= 0) throw HardwareError("motor board: no answer");
    pollfd p{fd_, POLLIN, 0};
    if (::poll(&p, 1, int(left)) <= 0) continue;
    char tmp[256];
    const ssize_t n = ::read(fd_, tmp, sizeof tmp);
    if (n <= 0) throw HardwareError("motor board: read failed (unplugged?)");
    buf_.append(tmp, size_t(n));
  }
}
void MotorBoard::send(const std::string& line) { write_bytes(line + "\n"); }
std::string MotorBoard::command(const std::string& line, std::chrono::milliseconds timeout) {
  send(line);
  const auto t_end = std::chrono::steady_clock::now() + timeout;
  for (;;) {   // other lines (a boot banner) are skipped
    std::string r = read_until("\n", std::chrono::duration_cast<std::chrono::milliseconds>(t_end - std::chrono::steady_clock::now()));
    while (!r.empty() && (r.back() == '\n' || r.back() == '\r')) r.pop_back();
    if (r.rfind("OK", 0) == 0) return r.size() > 3 ? r.substr(3) : "";
    if (r.rfind("ERR", 0) == 0) throw HardwareError("motor board: " + (r.size() > 4 ? r.substr(4) : r));
  }
}
}  // namespace scanner
```

- [ ] **Step 5:** `docker/build.sh test -R MotorBoard`. Expected: 4 pass.

- [ ] **Step 6: Config.** Add `MotorConfig` (above) to `config.hpp` and `MotorConfig motor;` to `Config`; parse section `"motor"` in `config.cpp` the way section `"io"` is parsed (`r.get(...)`, `r.finish()`), then:

```cpp
if (!(x.step_deg > 0 && x.step_deg < 45)) throw ConfigError(name + ": motor.step_deg must be above 0 and below 45");
```
Add to `config/scanner.json`: `"motor": { "device": "/dev/scanner-motor", "step_deg": 30, "firmware": "/usr/share/scanner/pico/main.py" }`.

- [ ] **Step 7: The command** (`src/cli/cmd_move.cpp`)

```cpp
#include <cstdio>
#include "cli/commands.hpp"
#include "cli/signals.hpp"
#include "io/motor_board.hpp"
namespace scanner {
// Turns the disc and waits until it has turned. Stop (SIGTERM) sends STOP to the board before the process ends.
int run_move(const Config& cfg, double deg) {
  using namespace std::chrono_literals;
  std::printf("move: turning %.1f deg\n", deg);
  std::fflush(stdout);
  MotorBoard board(cfg.motor.device);
  SignalCleanupScope stop([&] { board.send("STOP"); });
  board.command("MOVE " + std::to_string(deg), 60s);
  return kExitOk;
}
}  // namespace scanner
```
In `commands.hpp`: `int run_move(const Config& cfg, double deg);`. In `main.cpp`:

```cpp
double move_deg = 0;
auto* move_cmd = app.add_subcommand("move", "Turn the disc by this many degrees (motor board on USB)");
move_cmd->add_option("deg", move_deg, "Relative angle in degrees")->required()->check(CLI::Range(-360.0, 360.0));
// with the other dispatches:
if (move_cmd->parsed()) return run_move(cfg, move_deg);
```

- [ ] **Step 8: Device access.** `config/99-scanner-motor.rules`:

```
# The SKR Pico running MicroPython (USB 2e8a:0005): group gpio (user scanner) may open it, as /dev/scanner-motor.
SUBSYSTEM=="tty", ATTRS{idVendor}=="2e8a", ATTRS{idProduct}=="0005", GROUP="gpio", MODE="0660", SYMLINK+="scanner-motor"
```
`CMakeLists.txt`: add it to the `install(FILES config/99-scanner-pwm.rules …)` line and to the conffiles string. `config/postinst`, inside `if [ -d /run/systemd/system ]; then`:

```sh
    udevadm control --reload || true
    udevadm trigger --subsystem-match=tty || true
```

- [ ] **Step 9:** `docker/build.sh test`. Expected: all pass.

---

### Task 2: The Pi installs the board firmware

**Files:**
- Move: `firmware/pico/main.py` → `firmware/scanner/pico/main.py` (the build container only sees `scanner/`)
- Create: `src/io/motor_update.hpp`, `src/io/motor_update.cpp`, `tests/io/test_motor_update.cpp`
- Modify: `src/cli/cmd_move.cpp`, `CMakeLists.txt`, `firmware/pico/README.md`

**Interfaces:**
- Consumes: `MotorBoard::write_bytes`, `read_until`, `command`.
- Produces: `std::string firmware_version(const std::string& source);` and `bool ensure_firmware(const std::filesystem::path& device, const std::filesystem::path& source_file);` (true = installed).

- [ ] **Step 1: Version in the firmware.** In `main.py` add `VERSION = "0.3"` and answer `PING` with `return "scanner-pico " + VERSION`.

- [ ] **Step 2: Failing tests** (`tests/io/test_motor_update.cpp`)

```cpp
#include <gtest/gtest.h>
#include <filesystem>
#include <fstream>
#include "io/motor_update.hpp"
#include "support/fake_board.hpp"
using namespace scanner;

namespace {
std::filesystem::path source_file() {
  const auto f = std::filesystem::temp_directory_path() / "motor_update_main.py";
  std::ofstream(f) << "VERSION = \"0.3\"\nprint('hi')\n";
  return f;
}
}
TEST(MotorUpdate, ReadsTheVersion) {
  EXPECT_EQ(firmware_version("x = 1\nVERSION = \"0.3\"\n"), "0.3");
  EXPECT_EQ(firmware_version("x = 1\n"), "");
}
TEST(MotorUpdate, SameVersionWritesNothing) {
  FakeBoard b([](const std::string&) { return "OK scanner-pico 0.3\r\n"; });
  EXPECT_FALSE(ensure_firmware(b.path, source_file()));
  EXPECT_EQ(b.got().find('\x01'), std::string::npos);
}
// Raw REPL: ctrl-A enters it, ctrl-D runs what was sent and answers "OK<stdout>\x04<stderr>\x04>".
TEST(MotorUpdate, OldVersionWritesMainNewThenRenames) {
  std::atomic<bool> updated{false};
  FakeBoard b([&](const std::string& line) -> std::string {
    if (line == "\x04") return "";   // the soft reset at the end
    if (line.find('\x01') != std::string::npos) return "raw REPL; CTRL-B to exit\r\n>";
    if (line.find('\x04') != std::string::npos) {
      if (line.find("os.rename") != std::string::npos) updated = true;
      return "OK\x04\x04>";
    }
    if (line.find("PING") != std::string::npos) return updated ? "OK scanner-pico 0.3\r\n" : "OK scanner-pico 0.2\r\n";
    return "";
  });
  EXPECT_TRUE(ensure_firmware(b.path, source_file()));
  const std::string g = b.got();
  EXPECT_LT(g.find("main.new"), g.find("os.rename('main.new','main.py')"));
}
```
The fake replies per line, so every control sequence the updater sends ends with `\n`.

- [ ] **Step 3:** `docker/build.sh test -R MotorUpdate`. Expected: build fails, header not found.

- [ ] **Step 4: Implement** `src/io/motor_update.cpp`

```cpp
#include "io/motor_update.hpp"
#include <fstream>
#include <iterator>
#include <thread>
#include "common/errors.hpp"
#include "io/motor_board.hpp"
namespace scanner {
using namespace std::chrono_literals;
std::string firmware_version(const std::string& source) {
  const std::string key = "VERSION = \"";
  const size_t a = source.find(key);
  if (a == std::string::npos) return "";
  const size_t b = source.find('"', a + key.size());
  return b == std::string::npos ? "" : source.substr(a + key.size(), b - a - key.size());
}
namespace {
std::string ping(MotorBoard& board) {
  try { return board.command("PING", 1500ms); } catch (const HardwareError&) { return ""; }   // no main.py yet
}
void run_raw(MotorBoard& board, const std::string& code) {   // one statement block in the raw REPL
  board.write_bytes(code + "\x04\n");
  board.read_until("OK", 3s);
  board.read_until("\x04", 5s);                              // stdout
  const std::string err = board.read_until("\x04", 5s);      // stderr
  board.read_until(">", 3s);
  if (err.size() > 1) throw HardwareError("motor board update: " + err.substr(0, err.size() - 1));
}
std::string py_bytes(const std::string& s) {
  static const char* hex = "0123456789abcdef";
  std::string o = "b'";
  for (const unsigned char c : s) { o += "\\x"; o += hex[c >> 4]; o += hex[c & 15]; }
  return o + "'";
}
}  // namespace
bool ensure_firmware(const std::filesystem::path& device, const std::filesystem::path& source_file) {
  std::ifstream in(source_file, std::ios::binary);
  const std::string source((std::istreambuf_iterator<char>(in)), {});
  const std::string want = firmware_version(source);
  if (want.empty()) throw HardwareError("no VERSION in " + source_file.string());
  MotorBoard board(device);
  if (ping(board) == "scanner-pico " + want) return false;
  board.write_bytes("\r\x03\x03\n");   // ctrl-C: stop main.py
  std::this_thread::sleep_for(200ms);
  board.write_bytes("\r\x01\n");       // ctrl-A: raw REPL
  board.read_until("raw REPL; CTRL-B to exit\r\n>", 3s);
  run_raw(board, "import os\nf=open('main.new','wb')");
  for (size_t i = 0; i < source.size(); i += 128) run_raw(board, "f.write(" + py_bytes(source.substr(i, 128)) + ")");
  run_raw(board, "f.close()\nos.rename('main.new','main.py')");   // the old firmware stays until here
  board.write_bytes("\x02\n");         // back to the friendly REPL
  std::this_thread::sleep_for(100ms);
  board.write_bytes("\x04\n");         // soft reset: main.py starts
  std::this_thread::sleep_for(1500ms);
  if (ping(board) != "scanner-pico " + want) throw HardwareError("motor board update: the new firmware does not answer");
  return true;
}
}  // namespace scanner
```
The newline after each control byte is harmless to MicroPython (it is skipped or starts an empty line).

- [ ] **Step 5:** `docker/build.sh test -R MotorUpdate`. Expected: 3 pass.

- [ ] **Step 6: Use it** in `run_move`, before `MotorBoard board(...)`:

```cpp
if (ensure_firmware(cfg.motor.device, cfg.motor.firmware)) std::printf("move: motor board firmware updated\n");
```
`CMakeLists.txt`: `install(FILES pico/main.py DESTINATION /usr/share/scanner/pico)`. Point `firmware/pico/README.md` at `../scanner/pico/main.py`, and say that the Pi installs new versions itself.

---

### Task 3: Shared pose and scan-pose functions, `scanner scan`

**Files:**
- Create: `src/capture/scan_loop.hpp`, `src/capture/scan_loop.cpp`, `src/cli/pose_scan.hpp`, `src/cli/cmd_scan_pose.cpp` (today's `cmd_scan.cpp`, renamed), `tests/capture/test_scan_loop.cpp`
- Modify: `src/cli/cmd_pose.cpp`, `src/cli/cmd_scan.cpp` (rewritten: the full scan), `src/cli/commands.hpp`, `src/cli/main.cpp`, `src/capture/capture_controller.{hpp,cpp}`, `README.md`

**Interfaces:**
- Consumes: `ensure_firmware`, `MotorBoard`, `Config::motor`.
- Produces:
  - `int scan_loop(int stations, const StationSteps& s);` with `struct StationSteps { std::function<int(int)> pose, scan, move; };` (argument: station 0..N-1; result: exit code).
  - `int measure_pose(const Config&, const CalibFile&, CaptureController&, const std::filesystem::path& out_json, bool hold);`
  - `int scan_pose(const Config&, const CalibFile&, CaptureController&, Servo*, const ScanArgs&);` with `struct ScanArgs { std::filesystem::path out_dir, pose_file; bool append = false; double seconds = 0, line_test_s = 0; size_t max_points = kDefaultMaxScanPoints; };`
  - `void CaptureController::use_gain(double gain);`
  - CLI `scanner scan --out DIR --pose FILE` (full scan) and `scanner scan-pose` (today's `scan`, same options)

- [ ] **Step 0: Rename today's command.** `git mv src/cli/cmd_scan.cpp src/cli/cmd_scan_pose.cpp`. Rename `run_scan` to `run_scan_pose` and `run_scan_bench` to `run_scan_pose_bench` (`commands.hpp`, `main.cpp`), and the subcommand `"scan"` to `"scan-pose"` with all its options (`--out --pose --append --bench --line-test --swept-laser --max-points`). Error texts say `scanner: scan-pose:`. Progress lines keep the `scan:` prefix, which the web page reads. Run `docker/build.sh test`. Expected: all pass.

- [ ] **Step 1: Failing test** (`tests/capture/test_scan_loop.cpp`)

```cpp
#include <gtest/gtest.h>
#include <string>
#include "capture/scan_loop.hpp"
using namespace scanner;

TEST(ScanLoop, PoseScanMoveForEveryStation) {
  std::string log;
  auto step = [&](char c) { return [&log, c](int k) { log += c + std::to_string(k) + " "; return 0; }; };
  EXPECT_EQ(scan_loop(2, {step('p'), step('s'), step('m')}), 0);
  EXPECT_EQ(log, "p0 s0 m0 p1 s1 m1 ");
}
TEST(ScanLoop, StopsAtTheFirstFailure) {
  std::string log;
  StationSteps s{[&](int k) { log += "p"; return k == 1 ? 1 : 0; }, [&](int) { log += "s"; return 0; }, [&](int) { log += "m"; return 0; }};
  EXPECT_EQ(scan_loop(12, s), 1);
  EXPECT_EQ(log, "psmp");
}
```

- [ ] **Step 2:** `docker/build.sh test -R ScanLoop`. Expected: build fails, header not found.

- [ ] **Step 3: The loop**

```cpp
// scan_loop.hpp
#pragma once
#include <functional>
namespace scanner {
struct StationSteps { std::function<int(int)> pose, scan, move; };
// For every station: pose, scan, move. The first non-zero result ends the loop and is returned.
int scan_loop(int stations, const StationSteps& s);
}  // namespace scanner
```
```cpp
// scan_loop.cpp
#include "capture/scan_loop.hpp"
namespace scanner {
int scan_loop(int stations, const StationSteps& s) {
  for (int k = 0; k < stations; ++k) {
    if (const int r = s.pose(k)) return r;
    if (const int r = s.scan(k)) return r;
    if (const int r = s.move(k)) return r;
  }
  return 0;
}
}  // namespace scanner
```

- [ ] **Step 4:** `docker/build.sh test -R ScanLoop`. Expected: 2 pass.

- [ ] **Step 5: Gain without reopening.** Gain is set when the cameras start. `pose` uses `turntable.gain`, `scan` uses `capture.gain` (both 6.0 by default).

```cpp
// CaptureController, public
void use_gain(double gain);   // restarts the streams only if the gain differs; the cameras stay open
// capture_controller.cpp
void CaptureController::use_gain(double gain) {
  if (gain == cfg_.gain) return;
  cfg_.gain = gain;
  c0_.stop();
  c1_.stop();
  start_cameras();
}
```

- [ ] **Step 6: `measure_pose`.** In `cmd_pose.cpp` move the body of `run_pose` from `const TurntableConfig& tc` to the end into `measure_pose`. Inside it, replace the `with_capture(cfg, cap, [&](CaptureController& ctl, Hardware&) {` wrapper with `ctl.use_gain(tc.gain);` followed by the lambda's statements. `run_pose` keeps the calibration checks and becomes:

```cpp
CaptureConfig cap = cfg.capture;
cap.gain = cfg.turntable.gain;
int r = kExitFail;
with_capture(cfg, cap, [&](CaptureController& ctl, Hardware&) { r = measure_pose(cfg, calib, ctl, out_json, hold); });
return r;
```

- [ ] **Step 7: `scan_pose`.** In `cmd_scan_pose.cpp` move everything in `run_scan_pose` from `const bool disc = …` to the closing of the `with_capture` lambda into `scan_pose`, with `out_dir`, `pose_file`, `append`, `line_test_s`, `max_points` read from `ScanArgs`, and `ctl.use_gain(cfg.capture.gain);` before the first snapshot. Add beside the line-test check in the stream callback:

```cpp
if (a.seconds > 0 && std::chrono::duration<double>(clock::now() - t_start).count() >= a.seconds) {
  std::printf("scan: %.1f s done, %zu points\n", a.seconds, out.points());
  std::fflush(stdout);
  return false;
}
```
`run_scan_pose` keeps what is above that block (servo creation, calibration load) and ends with:

```cpp
int r = kExitFail;
with_capture(cfg, cfg.capture, [&](CaptureController& ctl, Hardware&) { r = scan_pose(cfg, calib, ctl, servo.get(), args); },
             [&] { if (servo) servo->finish(cfg.io.servo_center_deg); });
return r;
```
`scan_pose` returns the same codes `run_scan_pose` returned for a missing or bad pose file. `pose_scan.hpp` declares the two functions and `ScanArgs`.

- [ ] **Step 8: The command** (the new `cmd_scan.cpp`). One signal cleanup only (the one in `with_capture`), so the motor STOP goes into `on_stop`.

```cpp
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <memory>
#include "calib/calib_file.hpp"
#include "capture/capture_controller.hpp"
#include "capture/scan_loop.hpp"
#include "cli/cli_util.hpp"
#include "cli/commands.hpp"
#include "cli/hardware.hpp"
#include "cli/pose_scan.hpp"
#include "cli/servo.hpp"
#include "common/errors.hpp"
#include "io/motor_board.hpp"
#include "io/motor_update.hpp"
namespace scanner {
int run_scan(const Config& cfg_in, const std::filesystem::path& out_dir, const std::filesystem::path& pose_file) {
  using namespace std::chrono_literals;
  Config cfg = cfg_in;
  const std::filesystem::path cf = calib_file(cfg);
  if (!std::filesystem::exists(cf)) {
    std::cerr << "scanner: scan: " << cf.string() << " not found: run calibrate first\n";
    return kExitNoCalib;
  }
  const CalibFile calib = load_calib(cf);
  if (!calib.turntable) {
    std::cerr << "scanner: scan: no turntable calibration (run turntable-calib)\n";
    return kExitNoCalib;
  }
  if (ensure_firmware(cfg.motor.device, cfg.motor.firmware)) std::printf("move: motor board firmware updated\n");
  MotorBoard board(cfg.motor.device);
  board.command("PING", 2s);   // fail before the cameras open
  std::unique_ptr<Servo> servo;
  if (cfg.io.servo_sweep) {
    try { servo = std::make_unique<Servo>(cfg.io); cfg.profile.swept_laser = true; }
    catch (const std::exception& e) { std::cerr << "warning: laser sweep off: " << e.what() << "\n"; }
  }
  const int stations = int(std::lround(360.0 / cfg.motor.step_deg));
  const double step = 360.0 / stations;
  int result = kExitFail;
  with_capture(cfg, cfg.capture, [&](CaptureController& ctl, Hardware&) {
    StationSteps s;
    s.pose = [&](int k) {
      std::printf("station: %d/%d\n", k + 1, stations);
      std::fflush(stdout);
      return measure_pose(cfg, calib, ctl, pose_file, false);
    };
    s.scan = [&](int k) {
      ScanArgs a;
      a.out_dir = out_dir; a.pose_file = pose_file; a.append = k > 0; a.seconds = cfg.io.servo_sweep_period_s;
      return scan_pose(cfg, calib, ctl, servo.get(), a);
    };
    s.move = [&](int) {
      std::printf("move: turning %.1f deg\n", step);
      std::fflush(stdout);
      board.command("MOVE " + std::to_string(step), 60s);
      return int(kExitOk);
    };
    result = scan_loop(stations, s);
  }, [&] {
    try { board.send("STOP"); } catch (...) {}
    if (servo) servo->finish(cfg.io.servo_center_deg);
  });
  return result;
}
}  // namespace scanner
```
In `commands.hpp`: `int run_scan(const Config& cfg, const std::filesystem::path& out_dir, const std::filesystem::path& pose_file);`. In `main.cpp`:

```cpp
std::string full_out = "/run/scanner/scan", full_pose = "/run/scanner/scan/pose.json";
auto* full = app.add_subcommand("scan", "Full scan: pose, scan-pose and move at every station, cameras open once");
full->add_option("--out", full_out, "Output directory (use RAM)")->capture_default_str();
full->add_option("--pose", full_pose, "Pose file, rewritten at every station")->capture_default_str();
if (full->parsed()) return run_scan(cfg, full_out, full_pose);
```

- [ ] **Step 9:** `docker/build.sh test`. Expected: all pass. The camera code is checked on the scanner (Task 5), including `scanner pose` and `scanner scan-pose` after the move into functions.

---

### Task 4: Web: Scan does the turn, Pose turns one step

**Files:** Modify `src/web/server.cpp`, `tests/web/test_server.cpp`, `web/app.js`, `web/index.html`, `web/dev/mock_api.py`

**Interfaces:**
- Consumes: `scanner move <deg>`, `scanner scan --out DIR --pose FILE`, `scanner scan-pose`, `Config::motor`.
- Produces: `/api/status` gets `"motor": bool` (`fs::exists(cfg.motor.device)`).

- [ ] **Step 1: Failing tests.** In `test_server.cpp`, set `o.cfg.motor.device = (dir / "motor").string();` in `Fixture`, so existing tests see no motor. Add:

```cpp
TEST(ScanApi, ScanRunsTheFullScanWhenTheMotorIsThere) {
  Fixture f;
  std::ofstream(f.dir / "motor") << "";
  auto a = f.client();
  ASSERT_EQ(post(a, "/api/scan")->status, 200);
  for (int i = 0; i < 500 && J(a.Get("/api/status"))["job"]["state"] == "running"; ++i) std::this_thread::sleep_for(10ms);
  const std::string dir = (f.dir / "scan").string();
  EXPECT_EQ(f.calls(), "--config " + (f.dir / "scanner.json").string() + " scan --out " + dir + " --pose " + dir + "/pose.json\n");
}
TEST(ScanApi, PoseTurnsOneStep) {
  Fixture f;
  auto a = f.client();
  EXPECT_EQ(post(a, "/api/pose")->status, 409);   // no motor board
  std::ofstream(f.dir / "motor") << "";
  ASSERT_EQ(post(a, "/api/pose")->status, 200);
  for (int i = 0; i < 200 && J(a.Get("/api/status"))["job"]["state"] == "running"; ++i) std::this_thread::sleep_for(10ms);
  EXPECT_NE(f.calls().find(" move 30"), std::string::npos);
  EXPECT_EQ(f.calls().find(" pose "), std::string::npos);
}
```
The existing resume test uses `/api/pose` to hold the pose. Change it to drop its hold steps: `/api/scan/resume` stays covered for "nothing to resume" (409) and for resuming after a Stop with a good pose file.

In `/api/scan/resume`, the command `"scan"` becomes `"scan-pose"`. Change the two existing expectations of `scan --out` (about lines 233 and 293 of `test_server.cpp`) to `scan-pose --out`. The fake CLI's `[ "$3" = scan ]` conditions become `[ "$3" = scan ] || [ "$3" = scan-pose ]`.

- [ ] **Step 2:** `docker/build.sh test -R ScanApi`. Expected: the two new tests fail.

- [ ] **Step 3: Server.** In `/api/status`: `j["motor"] = fs::exists(o_.cfg.motor.device);`. Replace the `start_job` in `/api/scan`:

```cpp
const std::string out = o_.scan_dir.string(), pose = pose_file().string();
if (fs::exists(o_.cfg.motor.device)) start_job(res, "scan", {cli({"scan", "--out", out, "--pose", pose})}, true);
else start_job(res, "scan", {cli({"pose", "--out", pose}), cli({"scan-pose", "--out", out, "--pose", pose})}, true);   // no motor: scan until Stop
```
with, in the file's anonymous namespace:

```cpp
std::string num(double v) { char b[32]; std::snprintf(b, sizeof b, "%g", v); return b; }
```
Replace the body of `/api/pose`:

```cpp
std::lock_guard<std::mutex> ops(ops_mu_);
require_no_job();
if (!fs::exists(o_.cfg.motor.device)) throw ProjectError(409, "the motor board is not connected");
start_job(res, "pose", {cli({"move", num(o_.cfg.motor.step_deg)})}, true);
```
The last move of `scanner scan` brings the disc back to where it started. The web job is named `scan` in both cases.

- [ ] **Step 4:** `docker/build.sh test`. Expected: all pass.

- [ ] **Step 5: Page.** `index.html`: remove `#resumeBtn`; set the Pose button's title to `Turns the disc one step (debug)`. `app.js`: remove the `resumeBtn` lines and click handler; then

```js
$('poseBtn').disabled = run || !st.motor;
// status text, first matches:
const station = (job.log || []).map((l) => (l.match(/station: (\d+\/\d+)/) || [])[1]).filter(Boolean).pop();
const turning = /^move:/.test(lastLine);
if (run && job.name === 'pose') text = 'Turning the disc…';
else if (scanRun && turning) text = 'Turning · ' + lastLine;
// the existing measuring / scanning texts follow; append (station ? ' · station ' + station : '') to them
```
In `renderScan`, set `measuring` from the last `pose:`/`scan:`/`move:` line, not from "no scan line yet":

```js
const phase = [...(job.log || [])].reverse().find((l) => /^(pose|scan|move):/.test(l)) || '';
const measuring = scanRun && !phase.startsWith('scan:');
```
Remove the two texts that mention Resume. `mock_api.py`: return `motor: true` in status and make `POST /api/pose` run a one-line `move` job.

- [ ] **Step 6:** `python3 web/dev/mock_api.py --three-root <three dir>`, open the page, press Pose and Scan. Expected: "Turning the disc…", then the scan states; no Resume button.

---

### Task 5: Ship and try on the scanner

**Files:** Modify `CMakeLists.txt` (0.2.62), `README.md` (commands `scan`, `scan-pose`, `move`; config `motor`; web buttons)

- [ ] **Step 1:** `docker/build.sh test && docker/build.sh update`. Expected: `dist/scanner-0.2.62.update`.
- [ ] **Step 2 (user):** Connect the board's USB to the Pi, VUSB jumper off, 12 V on. Install the update in Settings → Updates.
- [ ] **Step 3 (user):** Press Pose once. Expected: first "motor board firmware updated", then a 30° turn.
- [ ] **Step 4 (user):** Press Scan with a part on the disc. Expected: 12 stations with the cameras opened once, the disc ends where it started. Report the total time and whether neighboring stations line up.
- [ ] **Step 4b (user):** Unplug the board's USB and press Scan. Expected: today's behavior (pose, then scan until Stop), so the moved pose and scan code still works.
- [ ] **Step 5 (user):** Press Scan, then Stop while the disc turns. Expected: the disc stops at once.
