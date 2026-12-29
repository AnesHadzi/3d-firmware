#include "web/job.hpp"
#include <cerrno>
#include <csignal>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>
#include <string_view>
#include "web/iso_time.hpp"
extern char** environ;
namespace scanner::web {
const char* to_string(JobState s) {
  switch (s) {
    case JobState::Idle: return "idle";
    case JobState::Running: return "running";
    case JobState::Done: return "done";
    case JobState::Failed: return "failed";
  }
  return "unknown";
}

JobRunner::JobRunner(Argv on_cancel, std::chrono::milliseconds kill_after, std::chrono::milliseconds off_timeout)
    : on_cancel_(std::move(on_cancel)), kill_after_(kill_after), off_timeout_(off_timeout) {}

JobRunner::~JobRunner() {
  cancel();
  if (thread_.joinable()) thread_.join();
}

bool JobRunner::start(const std::string& name, std::vector<Argv> commands, bool off_on_failure) {
  std::unique_lock<std::mutex> g(mu_);
  if (!worker_done_ || cancelling_) return false;
  if (thread_.joinable()) thread_.join();   // the previous worker has finished
  st_ = JobStatus{name, JobState::Running, std::nullopt, {}, iso8601_now()};
  started_ = std::chrono::steady_clock::now();
  log_.clear();
  cancel_requested_ = false;
  worker_done_ = false;
  thread_ = std::thread(&JobRunner::worker, this, std::move(commands), off_on_failure);
  return true;
}

void JobRunner::worker(std::vector<Argv> commands, bool off_on_failure) {
  int code = 0, signo = 0;
  for (const Argv& argv : commands) {
    code = run_one(argv, true, {}, &signo);
    std::lock_guard<std::mutex> g(mu_);
    if (code != 0 || cancel_requested_) break;
  }
  bool cancelled;
  {
    std::lock_guard<std::mutex> g(mu_);
    cancelled = cancel_requested_;
  }
  // A crashed or failed capture may have left the laser or PWM on: switch everything off (cancel() does its own).
  const bool off = !cancelled && !on_cancel_.empty() && (signo != 0 || (code != 0 && off_on_failure));
  if (signo) append_log("killed by signal " + std::to_string(signo) + (off ? ": running off" : ""));
  else if (off) append_log("failed: running off");
  if (off) run_off();
  std::lock_guard<std::mutex> g(mu_);
  st_.exit_code = code;
  st_.elapsed_s = elapsed();
  st_.state = code == 0 && !cancel_requested_ ? JobState::Done : JobState::Failed;
  worker_done_ = true;
  cv_.notify_all();
}

double JobRunner::elapsed() const { return std::chrono::duration<double>(std::chrono::steady_clock::now() - started_).count(); }

void JobRunner::append_log(const std::string& line) {
  std::lock_guard<std::mutex> g(mu_);
  log_.push_back(line);
  constexpr std::string_view kStation = "station: ";
  if (line.starts_with(kStation)) { st_.station = line.substr(kStation.size()); st_.station_s = elapsed(); }
  while (log_.size() > kLogLines) log_.pop_front();
}

void JobRunner::run_off() { run_one(on_cancel_, false, off_timeout_); }

int JobRunner::run_one(const Argv& argv, bool track, std::chrono::milliseconds timeout, int* signo) {
  if (signo) *signo = 0;
  if (argv.empty()) return -1;
  int fds[2];
  if (::pipe2(fds, O_CLOEXEC) != 0) {
    append_log(std::string("cannot create pipe: ") + std::strerror(errno));
    return -1;
  }
  posix_spawn_file_actions_t fa;
  posix_spawn_file_actions_init(&fa);
  posix_spawn_file_actions_addopen(&fa, 0, "/dev/null", O_RDONLY, 0);
  posix_spawn_file_actions_adddup2(&fa, fds[1], 1);
  posix_spawn_file_actions_adddup2(&fa, fds[1], 2);
  posix_spawn_file_actions_addclosefrom_np(&fa, 3);   // no inherited sockets or lock files
  posix_spawnattr_t at;
  posix_spawnattr_init(&at);
  sigset_t none, defaults;
  sigemptyset(&none);
  sigemptyset(&defaults);
  for (int s : {SIGINT, SIGTERM, SIGHUP, SIGQUIT, SIGPIPE}) sigaddset(&defaults, s);
  posix_spawnattr_setsigmask(&at, &none);          // the server blocks the termination signals in all threads
  posix_spawnattr_setsigdefault(&at, &defaults);   // and ignores SIGPIPE
  posix_spawnattr_setpgroup(&at, 0);               // own process group: cancel signals the whole command
  posix_spawnattr_setflags(&at, POSIX_SPAWN_SETPGROUP | POSIX_SPAWN_SETSIGMASK | POSIX_SPAWN_SETSIGDEF);
  std::vector<char*> args;
  for (const std::string& a : argv) args.push_back(const_cast<char*>(a.c_str()));
  args.push_back(nullptr);
  pid_t pid = -1;
  int err;
  {
    std::lock_guard<std::mutex> g(mu_);   // a cancel that came first wins; a later one sees pgid_
    err = track && cancel_requested_ ? ECANCELED : posix_spawnp(&pid, args[0], &fa, &at, args.data(), environ);
    if (!err && track) pgid_ = pid;
  }
  posix_spawn_file_actions_destroy(&fa);
  posix_spawnattr_destroy(&at);
  ::close(fds[1]);
  if (err) {
    ::close(fds[0]);
    append_log("cannot run " + argv[0] + ": " + std::strerror(err));
    return -1;
  }
  std::string partial;
  char buf[4096];
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  bool killed = timeout.count() <= 0;   // nothing to enforce
  for (;;) {
    if (!killed) {
      const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now());
      pollfd p{fds[0], POLLIN, 0};
      const int r = left.count() > 0 ? ::poll(&p, 1, int(left.count())) : 0;
      if (r < 0 && errno == EINTR) continue;
      if (r == 0) {
        ::kill(-pid, SIGKILL);
        append_log("off timed out: killed");
        killed = true;
        continue;
      }
    }
    const ssize_t n = ::read(fds[0], buf, sizeof buf);
    if (n < 0 && errno == EINTR) continue;
    if (n <= 0) break;
    for (ssize_t i = 0; i < n; ++i) {
      if (buf[i] == '\n' || buf[i] == '\r') {
        if (!partial.empty()) append_log(partial);
        partial.clear();
      } else {
        partial += buf[i];
      }
    }
  }
  if (!partial.empty()) append_log(partial);
  ::close(fds[0]);
  int status = 0;
  while (::waitpid(pid, &status, 0) < 0 && errno == EINTR) {}
  if (track) {
    std::lock_guard<std::mutex> g(mu_);
    pgid_ = 0;
  }
  if (WIFEXITED(status)) return WEXITSTATUS(status);
  if (WIFSIGNALED(status)) {
    if (signo) *signo = WTERMSIG(status);
    return 128 + WTERMSIG(status);
  }
  return -1;
}

void JobRunner::cancel() {
  std::lock_guard<std::mutex> serial(cancel_mu_);
  {
    std::unique_lock<std::mutex> g(mu_);
    if (worker_done_) return;
    cancelling_ = true;
    cancel_requested_ = true;
    if (pgid_ > 0) ::kill(-pgid_, SIGTERM);
    if (!cv_.wait_for(g, kill_after_, [this] { return worker_done_; })) {
      if (pgid_ > 0) ::kill(-pgid_, SIGKILL);
      cv_.wait(g, [this] { return worker_done_; });
    }
  }
  if (thread_.joinable()) thread_.join();
  append_log("cancelled");
  if (!on_cancel_.empty()) run_off();
  std::lock_guard<std::mutex> g(mu_);
  st_.state = JobState::Failed;
  st_.cancelled = true;
  cancelling_ = false;
}

bool JobRunner::running() const {
  std::lock_guard<std::mutex> g(mu_);
  return !worker_done_ || cancelling_;
}

JobStatus JobRunner::status() const {
  std::lock_guard<std::mutex> g(mu_);
  JobStatus s = st_;
  if (s.state == JobState::Running) s.elapsed_s = elapsed();
  s.log.assign(log_.begin(), log_.end());
  return s;
}

void JobRunner::wait() {
  std::unique_lock<std::mutex> g(mu_);
  cv_.wait(g, [this] { return worker_done_; });
}
}  // namespace scanner::web
