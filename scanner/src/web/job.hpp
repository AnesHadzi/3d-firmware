#pragma once
#include <chrono>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <optional>
#include <string>
#include <sys/types.h>
#include <thread>
#include <vector>
namespace scanner::web {
enum class JobState { Idle, Running, Done, Failed };
const char* to_string(JobState s);   // "idle", "running", "done", "failed"
struct JobStatus {
  std::string name; JobState state = JobState::Idle; std::optional<int> exit_code;
  std::vector<std::string> log;   // last lines of stdout+stderr
  std::string started_at;         // ISO 8601, empty if never started
  bool cancelled = false;         // ended by cancel() (user or lease expiry)
  double elapsed_s = 0;           // since the start, by a clock that never jumps; stands still once the job is over
  std::string station{};          // "3/15" of the last "station: 3/15" line: the log forgets it within a station
  double station_s = 0;           // elapsed_s when that line came
};
// Runs one job at a time: a list of commands, sequentially, each in its own process group (posix_spawn), stopping at
// the first failure. stdout and stderr go into the log (last 50 lines). Thread-safe.
class JobRunner {
public:
  using Argv = std::vector<std::string>;
  static constexpr size_t kLogLines = 50;
  // on_cancel (e.g. `scanner off`; empty = nothing) runs after a cancelled job, after a command killed by a signal,
  // and after a failed job started with off_on_failure. It is SIGKILLed after off_timeout.
  // kill_after: SIGTERM -> SIGKILL delay of cancel().
  explicit JobRunner(Argv on_cancel = {}, std::chrono::milliseconds kill_after = std::chrono::seconds(5),
                     std::chrono::milliseconds off_timeout = std::chrono::seconds(10));
  ~JobRunner();   // cancels a running job
  JobRunner(const JobRunner&) = delete;
  JobRunner& operator=(const JobRunner&) = delete;
  // False if a job is running (check and start are atomic).
  bool start(const std::string& name, std::vector<Argv> commands, bool off_on_failure = false);
  // If a job is running: SIGTERM to its process group, SIGKILL after kill_after, wait for it, then run on_cancel.
  // Blocks until all that is done. The job ends Failed.
  void cancel();
  bool running() const;   // also true while a cancel is in progress
  JobStatus status() const;
  void wait();            // until the current job (if any) has finished
private:
  void worker(std::vector<Argv> commands, bool off_on_failure);
  // Exit code (128+signal if killed, *signo = the signal), -1 if it could not be started. track: the command is the
  // job's (cancel() signals it). timeout > 0: SIGKILL after that long.
  int run_one(const Argv& argv, bool track, std::chrono::milliseconds timeout = {}, int* signo = nullptr);
  void run_off();
  void append_log(const std::string& line);
  Argv on_cancel_;
  std::chrono::milliseconds kill_after_, off_timeout_;
  mutable std::mutex mu_;
  std::condition_variable cv_;
  std::mutex cancel_mu_;      // serializes cancel()
  double elapsed() const;     // with mu_ held
  JobStatus st_;
  std::chrono::steady_clock::time_point started_;
  std::deque<std::string> log_;
  bool cancelling_ = false, cancel_requested_ = false, worker_done_ = true;
  pid_t pgid_ = 0;            // process group of the running command, 0 if none
  std::thread thread_;
};
}  // namespace scanner::web
