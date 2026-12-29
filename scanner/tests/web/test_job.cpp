#include <gtest/gtest.h>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <thread>
#include <unistd.h>
#include "web/job.hpp"
namespace fs = std::filesystem;
using namespace scanner::web;
using namespace std::chrono_literals;

namespace {
JobRunner::Argv sh(const std::string& script) { return {"/bin/sh", "-c", script}; }
bool wait_until(const std::function<bool()>& f, std::chrono::milliseconds limit = 5s) {
  const auto end = std::chrono::steady_clock::now() + limit;
  while (std::chrono::steady_clock::now() < end) {
    if (f()) return true;
    std::this_thread::sleep_for(10ms);
  }
  return f();
}
fs::path tmp_file(const std::string& name) {
  return fs::temp_directory_path() / ("scanner_job_" + std::to_string(getpid()) + "_" + name);
}
}  // namespace

TEST(JobRunner, IdleInitially) {
  JobRunner r;
  const JobStatus s = r.status();
  EXPECT_EQ(s.state, JobState::Idle);
  EXPECT_FALSE(s.exit_code);
  EXPECT_FALSE(r.running());
}

TEST(JobRunner, RunsCommandsInOrderAndSucceeds) {
  JobRunner r;
  ASSERT_TRUE(r.start("demo", {sh("echo one"), sh("echo two >&2"), sh("echo three")}));
  r.wait();
  const JobStatus s = r.status();
  EXPECT_EQ(s.name, "demo");
  EXPECT_EQ(s.state, JobState::Done);
  ASSERT_TRUE(s.exit_code);
  EXPECT_EQ(*s.exit_code, 0);
  EXPECT_EQ(s.log, (std::vector<std::string>{"one", "two", "three"}));
  EXPECT_FALSE(s.started_at.empty());
}

// The log keeps 50 lines and a scan prints more than that at one station: the station is remembered apart from it.
TEST(JobRunner, RemembersTheStationAndWhenItBegan) {
  JobRunner r;
  ASSERT_TRUE(r.start("scan", {sh("echo 'station: 1/3'; sleep 0.3; echo 'station: 2/3'; for i in $(seq 60); do echo x; done; sleep 0.3")}));
  r.wait();
  const JobStatus s = r.status();
  EXPECT_EQ(s.log.front(), "x");
  EXPECT_EQ(s.station, "2/3");
  EXPECT_GE(s.station_s, 0.3);
  EXPECT_GE(s.elapsed_s, s.station_s + 0.25);
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  EXPECT_EQ(r.status().elapsed_s, s.elapsed_s);   // stands still once the job is over
  ASSERT_TRUE(r.start("pose", {sh("true")}));
  r.wait();
  EXPECT_EQ(r.status().station, "");
  EXPECT_LT(r.status().elapsed_s, s.elapsed_s);
}

TEST(JobRunner, FailureStopsTheSequence) {
  JobRunner r;
  ASSERT_TRUE(r.start("f", {sh("echo a; exit 3"), sh("echo never")}));
  r.wait();
  const JobStatus s = r.status();
  EXPECT_EQ(s.state, JobState::Failed);
  ASSERT_TRUE(s.exit_code);
  EXPECT_EQ(*s.exit_code, 3);
  EXPECT_EQ(s.log, (std::vector<std::string>{"a"}));
}

TEST(JobRunner, MissingProgramFails) {
  JobRunner r;
  ASSERT_TRUE(r.start("x", {{"/nonexistent/program"}}));
  r.wait();
  EXPECT_EQ(r.status().state, JobState::Failed);
  EXPECT_FALSE(r.status().log.empty());
}

TEST(JobRunner, OneJobAtATime) {
  JobRunner r;
  ASSERT_TRUE(r.start("long", {sh("sleep 0.3")}));
  EXPECT_TRUE(r.running());
  EXPECT_EQ(r.status().state, JobState::Running);
  EXPECT_FALSE(r.start("other", {sh("true")}));
  r.wait();
  EXPECT_FALSE(r.running());
  EXPECT_TRUE(r.start("again", {sh("true")}));
  r.wait();
  EXPECT_EQ(r.status().name, "again");
  EXPECT_EQ(r.status().state, JobState::Done);
}

TEST(JobRunner, LogKeepsLast50Lines) {
  JobRunner r;
  ASSERT_TRUE(r.start("many", {sh("i=1; while [ $i -le 120 ]; do echo line$i; i=$((i+1)); done")}));
  r.wait();
  const JobStatus s = r.status();
  ASSERT_EQ(s.log.size(), 50u);
  EXPECT_EQ(s.log.front(), "line71");
  EXPECT_EQ(s.log.back(), "line120");
}

TEST(JobRunner, CancelSendsSigtermThenRunsOnCancel) {
  const fs::path marker = tmp_file("cancel");
  fs::remove(marker);
  JobRunner r(sh("echo off-ran > " + marker.string()), 5s);
  ASSERT_TRUE(r.start("c", {sh("trap 'echo got-term; exit 7' TERM; echo started; while :; do sleep 0.05; done"),
                            sh("echo never")}));
  ASSERT_TRUE(wait_until([&] { return !r.status().log.empty(); }));
  const auto t0 = std::chrono::steady_clock::now();
  r.cancel();
  EXPECT_LT(std::chrono::steady_clock::now() - t0, 3s);
  const JobStatus s = r.status();
  EXPECT_EQ(s.state, JobState::Failed);
  EXPECT_FALSE(r.running());
  EXPECT_NE(std::find(s.log.begin(), s.log.end(), "got-term"), s.log.end());
  EXPECT_EQ(std::find(s.log.begin(), s.log.end(), "never"), s.log.end());
  EXPECT_TRUE(fs::exists(marker));
  EXPECT_TRUE(s.cancelled);
  fs::remove(marker);
}

TEST(JobRunner, CancelEscalatesToSigkill) {
  JobRunner r({}, 300ms);
  ASSERT_TRUE(r.start("stubborn", {sh("trap '' TERM; echo started; while :; do sleep 0.05; done")}));
  ASSERT_TRUE(wait_until([&] { return !r.status().log.empty(); }));
  const auto t0 = std::chrono::steady_clock::now();
  r.cancel();
  const auto dt = std::chrono::steady_clock::now() - t0;
  EXPECT_GE(dt, 250ms);
  EXPECT_LT(dt, 3s);
  EXPECT_EQ(r.status().state, JobState::Failed);
  EXPECT_FALSE(r.running());
}

TEST(JobRunner, CancelWhenIdleIsHarmless) {
  JobRunner r(sh("true"));
  r.cancel();
  EXPECT_EQ(r.status().state, JobState::Idle);
}

TEST(JobRunner, StateNamesForJson) {
  EXPECT_STREQ(to_string(JobState::Idle), "idle");
  EXPECT_STREQ(to_string(JobState::Running), "running");
  EXPECT_STREQ(to_string(JobState::Done), "done");
  EXPECT_STREQ(to_string(JobState::Failed), "failed");
}

TEST(JobRunner, SignalKilledCommandRunsOnCancel) {
  const fs::path marker = tmp_file("segv");
  fs::remove(marker);
  JobRunner r(sh("echo off > " + marker.string()));
  ASSERT_TRUE(r.start("crash", {sh("kill -SEGV $$"), sh("echo never")}));
  r.wait();
  const JobStatus s = r.status();
  EXPECT_EQ(s.state, JobState::Failed);
  EXPECT_FALSE(s.cancelled);
  EXPECT_TRUE(fs::exists(marker));
  EXPECT_NE(std::find(s.log.begin(), s.log.end(), "killed by signal 11: running off"), s.log.end());
  fs::remove(marker);
}

TEST(JobRunner, FailedJobRunsOnCancelOnlyIfAsked) {
  const fs::path marker = tmp_file("fail_off");
  fs::remove(marker);
  JobRunner r(sh("echo off > " + marker.string()));
  ASSERT_TRUE(r.start("plain", {sh("exit 1")}));
  r.wait();
  EXPECT_FALSE(fs::exists(marker));
  ASSERT_TRUE(r.start("capture", {sh("exit 1")}, true));
  r.wait();
  EXPECT_TRUE(fs::exists(marker));
  EXPECT_FALSE(r.status().cancelled);
  fs::remove(marker);
  ASSERT_TRUE(r.start("capture-ok", {sh("true")}, true));
  r.wait();
  EXPECT_FALSE(fs::exists(marker));   // success: no off
}

TEST(JobRunner, OnCancelCommandIsBounded) {
  JobRunner r(sh("echo off-start; exec sleep 30"), 5s, 300ms);
  ASSERT_TRUE(r.start("capture", {sh("exit 1")}, true));
  const auto t0 = std::chrono::steady_clock::now();
  r.wait();
  EXPECT_LT(std::chrono::steady_clock::now() - t0, 3s);
  const JobStatus s = r.status();
  EXPECT_NE(std::find(s.log.begin(), s.log.end(), "off timed out: killed"), s.log.end());
  EXPECT_FALSE(r.running());
}
