#include "cli/signals.hpp"
#include <csignal>
#include <cstring>
#include <mutex>
#include <pthread.h>
#include <thread>
namespace scanner {
namespace {
std::mutex g_mutex;                       // guards g_cleanup; held while the cleanup runs
std::function<void()> g_cleanup;
std::once_flag g_started;

sigset_t term_set() {
  sigset_t s;
  sigemptyset(&s);
  for (int sig : {SIGINT, SIGTERM, SIGHUP, SIGQUIT}) sigaddset(&s, sig);
  return s;
}

void watcher() {
  const sigset_t set = term_set();
  int sig = 0;
  while (sigwait(&set, &sig) != 0) {}
  {
    std::lock_guard<std::mutex> l(g_mutex);   // runs once: this thread never returns to sigwait
    if (g_cleanup) {
      try { g_cleanup(); } catch (...) {}
    }
  }
  struct sigaction sa;
  std::memset(&sa, 0, sizeof sa);
  sa.sa_handler = SIG_DFL;
  sigemptyset(&sa.sa_mask);
  sigaction(sig, &sa, nullptr);
  sigset_t one;
  sigemptyset(&one);
  sigaddset(&one, sig);
  pthread_sigmask(SIG_UNBLOCK, &one, nullptr);
  raise(sig);   // default action: terminates the process
  std::_Exit(128 + sig);   // not reached
}
}  // namespace

void block_termination_signals() {
  std::call_once(g_started, [] {
    // A closed stdout pipe (e.g. `scanner ... | head`) must become an EPIPE error that unwinds through all_off(),
    // not a silent death with the laser on.
    struct sigaction ign;
    std::memset(&ign, 0, sizeof ign);
    ign.sa_handler = SIG_IGN;
    sigemptyset(&ign.sa_mask);
    sigaction(SIGPIPE, &ign, nullptr);
    const sigset_t set = term_set();
    pthread_sigmask(SIG_BLOCK, &set, nullptr);
    std::thread(watcher).detach();   // inherits the mask; sigwait needs the signals blocked
  });
}

void install_cleanup_on_signal(std::function<void()> cleanup) {
  block_termination_signals();
  std::lock_guard<std::mutex> l(g_mutex);
  g_cleanup = std::move(cleanup);
}

void clear_cleanup_on_signal() {
  std::lock_guard<std::mutex> l(g_mutex);
  g_cleanup = nullptr;
}
}  // namespace scanner
