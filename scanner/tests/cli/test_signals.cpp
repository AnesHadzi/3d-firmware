#include <gtest/gtest.h>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <string>
#include <thread>
#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>
#include "cli/signals.hpp"
namespace fs = std::filesystem;
using namespace scanner;

namespace {
// Forks a child that blocks the termination signals (as main() does), runs body, then waits up to 5 s for the
// signal to kill it; exits 0 if it survives. Returns the child's wait status.
template <class F>
int run_child(F body) {
  const pid_t pid = fork();
  if (pid == 0) {
    block_termination_signals();
    body();
    for (int i = 0; i < 500; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    _exit(0);
  }
  int st = 0;
  waitpid(pid, &st, 0);
  return st;
}
fs::path marker(const std::string& name) {
  return fs::temp_directory_path() / ("scanner_sig_" + std::to_string(getpid()) + "_" + name);
}
std::string read_all(const fs::path& f) {
  std::ifstream in(f);
  std::string s;
  in >> s;
  return s;
}
}  // namespace

TEST(CliSignals, SigtermRunsCleanupOnceThenDiesBySigterm) {
  const fs::path m = marker("term");
  fs::remove(m);
  const int st = run_child([&] {
    install_cleanup_on_signal([&] { std::ofstream(m, std::ios::app) << "x"; });
    kill(getpid(), SIGTERM);   // process-directed, like Ctrl-C or systemd
  });
  ASSERT_TRUE(WIFSIGNALED(st)) << "child exited normally with " << (WIFEXITED(st) ? WEXITSTATUS(st) : -1);
  EXPECT_EQ(WTERMSIG(st), SIGTERM);
  EXPECT_EQ(read_all(m), "x");
  fs::remove(m);
}

TEST(CliSignals, SigintRunsCleanup) {
  const fs::path m = marker("int");
  fs::remove(m);
  const int st = run_child([&] {
    install_cleanup_on_signal([&] { std::ofstream(m) << "x"; });
    kill(getpid(), SIGINT);
  });
  ASSERT_TRUE(WIFSIGNALED(st));
  EXPECT_EQ(WTERMSIG(st), SIGINT);
  EXPECT_TRUE(fs::exists(m));
  fs::remove(m);
}

TEST(CliSignals, SecondSignalDuringCleanupDoesNotRunItTwice) {
  const fs::path m = marker("twice");
  fs::remove(m);
  const int st = run_child([&] {
    install_cleanup_on_signal([&] {
      std::ofstream(m, std::ios::app) << "x";
      std::this_thread::sleep_for(std::chrono::milliseconds(300));   // second signal lands meanwhile
    });
    kill(getpid(), SIGINT);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    kill(getpid(), SIGTERM);
    kill(getpid(), SIGINT);
  });
  ASSERT_TRUE(WIFSIGNALED(st));
  EXPECT_EQ(WTERMSIG(st), SIGINT);   // the first signal decides the exit status
  EXPECT_EQ(read_all(m), "x");
  fs::remove(m);
}

TEST(CliSignals, AllocatingMainThreadDoesNotBlockCleanup) {
  // The old in-handler cleanup could deadlock on the malloc lock; the watcher thread runs on a normal stack.
  const fs::path m = marker("alloc");
  fs::remove(m);
  const int st = run_child([&] {
    install_cleanup_on_signal([&] { std::string s(1 << 20, 'a'); std::ofstream(m) << "x" << s.size(); });
    std::thread([] { std::this_thread::sleep_for(std::chrono::milliseconds(50)); kill(getpid(), SIGTERM); }).detach();
    for (int i = 0; i < 2000000; ++i) { std::string* p = new std::string(100 + i % 50, 'b'); delete p; }
  });
  ASSERT_TRUE(WIFSIGNALED(st));
  EXPECT_EQ(WTERMSIG(st), SIGTERM);
  EXPECT_EQ(read_all(m), "x1048576");
  fs::remove(m);
}

TEST(CliSignals, ClearedCleanupIsNotCalledButSignalStillKills) {
  const fs::path m = marker("cleared");
  fs::remove(m);
  const int st = run_child([&] {
    { SignalCleanupScope scope([&] { std::ofstream(m) << "x"; }); }
    kill(getpid(), SIGTERM);
  });
  ASSERT_TRUE(WIFSIGNALED(st));
  EXPECT_EQ(WTERMSIG(st), SIGTERM);
  EXPECT_FALSE(fs::exists(m));
}

TEST(CliSignals, SigquitRunsCleanup) {
  const fs::path m = marker("quit");
  fs::remove(m);
  const int st = run_child([&] {
    const rlimit no_core{0, 0};
    setrlimit(RLIMIT_CORE, &no_core);   // SIGQUIT's default action dumps core
    install_cleanup_on_signal([&] { std::ofstream(m) << "x"; });
    kill(getpid(), SIGQUIT);
  });
  ASSERT_TRUE(WIFSIGNALED(st));
  EXPECT_EQ(WTERMSIG(st), SIGQUIT);
  EXPECT_EQ(read_all(m), "x");
  fs::remove(m);
}

TEST(CliSignals, SigpipeIsIgnoredSoWritesFailWithEpipe) {
  const pid_t pid = fork();
  if (pid == 0) {
    block_termination_signals();
    struct sigaction cur;
    sigaction(SIGPIPE, nullptr, &cur);
    int fds[2];
    if (cur.sa_handler != SIG_IGN || pipe(fds) != 0) _exit(10);
    close(fds[0]);
    const ssize_t n = write(fds[1], "x", 1);   // would kill the process with SIGPIPE if not ignored
    _exit(n < 0 && errno == EPIPE ? 0 : 11);
  }
  int st = 0;
  waitpid(pid, &st, 0);
  ASSERT_TRUE(WIFEXITED(st)) << "killed by signal " << (WIFSIGNALED(st) ? WTERMSIG(st) : -1);
  EXPECT_EQ(WEXITSTATUS(st), 0);
}
