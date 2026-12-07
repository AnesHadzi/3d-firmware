#pragma once
#include <functional>
namespace scanner {
// Ignores SIGPIPE (writes to a closed pipe fail with EPIPE instead of killing the process) and
// blocks SIGINT/SIGTERM/SIGHUP/SIGQUIT in the calling thread and starts one watcher thread that waits for them with
// sigwait(). Call first thing in main(), before any other thread (libcamera's) exists, so every thread inherits
// the mask and no signal ever runs code in an async handler. Idempotent.
// On a signal the watcher runs the registered cleanup once on its normal stack, then restores the default action,
// unblocks the signal and re-raises it (the exit status still shows the signal). Further signals that arrive while
// the cleanup runs stay pending and do not run it again.
void block_termination_signals();
// Registers the cleanup (replacing any previous one). Calls block_termination_signals() as a fallback, which only
// protects threads created afterwards.
void install_cleanup_on_signal(std::function<void()> cleanup);
// Forgets the cleanup; waits for a cleanup already running, so the objects it references may be destroyed after.
void clear_cleanup_on_signal();
// RAII: install on construction, clear on destruction.
class SignalCleanupScope {
public:
  explicit SignalCleanupScope(std::function<void()> cleanup) { install_cleanup_on_signal(std::move(cleanup)); }
  ~SignalCleanupScope() { clear_cleanup_on_signal(); }
  SignalCleanupScope(const SignalCleanupScope&) = delete;
  SignalCleanupScope& operator=(const SignalCleanupScope&) = delete;
};
}  // namespace scanner
