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
