#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include <cstring>
#include <functional>
#include <iostream>
#include <poll.h>
#include <sstream>
#include <string>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <thread>
#include <unistd.h>

#include "../src/tracker/video.hpp"

static bool expect(const bool condition, const char *what) {
  if (!condition) {
    std::cerr << "FAILED: " << what << std::endl;
  }
  return condition;
}

static int makeListenSocket(const std::string &path) {
  const int fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
  if (fd < 0) return -1;
  struct sockaddr_un addr {};
  addr.sun_family = AF_UNIX;
  std::strncpy(addr.sun_path, path.c_str(), sizeof(addr.sun_path) - 1);
  if (::bind(fd, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) < 0 ||
      ::listen(fd, 4) < 0) {
    ::close(fd);
    return -1;
  }
  return fd;
}

static int makeRingMemfd(const uint32_t slot_count, const uint32_t slot_bytes,
                         size_t &shm_bytes) {
  shm_bytes = sizeof(de::framebus::FrameBusRingHeader) +
              static_cast<size_t>(slot_count) * slot_bytes;
  const int fd = memfd_create("de_test_ring", 0);
  if (fd < 0) return -1;
  if (::ftruncate(fd, static_cast<off_t>(shm_bytes)) != 0) {
    ::close(fd);
    return -1;
  }
  void *map =
      ::mmap(nullptr, shm_bytes, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
  if (map == MAP_FAILED) {
    ::close(fd);
    return -1;
  }
  auto *ring = new (map) de::framebus::FrameBusRingHeader();
  ring->magic = de::framebus::kMagic;
  ring->version = de::framebus::kVersion;
  ring->slot_count = slot_count;
  ring->slot_bytes = slot_bytes;
  ring->write_seq.store(0);
  ::munmap(map, shm_bytes);
  return fd;
}

static bool sendFd(const int sock, const int fd) {
  char data = 0;
  struct iovec iov { &data, 1 };
  char control[CMSG_SPACE(sizeof(int))] {};
  struct msghdr msg {};
  msg.msg_iov = &iov;
  msg.msg_iovlen = 1;
  msg.msg_control = control;
  msg.msg_controllen = sizeof(control);
  struct cmsghdr *cmsg = CMSG_FIRSTHDR(&msg);
  cmsg->cmsg_level = SOL_SOCKET;
  cmsg->cmsg_type = SCM_RIGHTS;
  cmsg->cmsg_len = CMSG_LEN(sizeof(int));
  std::memcpy(CMSG_DATA(cmsg), &fd, sizeof(fd));
  return ::sendmsg(sock, &msg, 0) == 1;
}

static void serveOnce(const int listen_fd, const std::string cam_id,
                      const int close_after_ms) {
  struct pollfd listen_poll { listen_fd, POLLIN, 0 };
  if (::poll(&listen_poll, 1, 3000) <= 0) return;

  const int conn = ::accept(listen_fd, nullptr, nullptr);
  if (conn < 0) return;

  de::tracker::channel_wire::FrameBusChannelRequest request {};
  size_t received = 0;
  while (received < sizeof(request)) {
    const ssize_t count =
        ::recv(conn, reinterpret_cast<char *>(&request) + received,
               sizeof(request) - received, 0);
    if (count <= 0) {
      ::close(conn);
      return;
    }
    received += static_cast<size_t>(count);
  }
  if (request.magic != de::tracker::channel_wire::kMagicChannelRequest) {
    ::close(conn);
    return;
  }

  const uint32_t slot_count = 2;
  const uint32_t slot_bytes =
      sizeof(de::framebus::FrameBusSlotHeader) + 4096;
  size_t shm_bytes = 0;
  const int ring_fd = makeRingMemfd(slot_count, slot_bytes, shm_bytes);
  if (ring_fd < 0) {
    ::close(conn);
    return;
  }

  de::tracker::channel_wire::FrameBusChannelReply reply {};
  reply.hello.magic = de::framebus::kMagic;
  reply.hello.version = de::framebus::kVersion;
  reply.hello.slot_count = slot_count;
  reply.hello.slot_bytes = slot_bytes;
  reply.hello.ring_header_bytes = sizeof(de::framebus::FrameBusRingHeader);
  reply.hello.shm_bytes = shm_bytes;
  reply.result = 0;
  reply.width = 64;
  reply.height = 48;
  reply.format = de::framebus::FRAME_FORMAT_GRAY8;
  reply.fps = 30;
  std::strncpy(reply.cam_id, cam_id.c_str(), sizeof(reply.cam_id) - 1);

  const bool sent =
      ::send(conn, &reply, sizeof(reply), MSG_NOSIGNAL) ==
          static_cast<ssize_t>(sizeof(reply)) &&
      sendFd(conn, ring_fd);
  ::close(ring_fd);
  if (!sent) {
    ::close(conn);
    return;
  }

  if (close_after_ms >= 0) {
    struct pollfd connection_poll { conn, POLLIN, 0 };
    ::poll(&connection_poll, 1, close_after_ms);
  } else {
    char byte;
    while (::recv(conn, &byte, 1, 0) > 0) {
    }
  }
  ::close(conn);
}

static std::string captureStdout(const std::function<void()> &run) {
  std::streambuf *previous = std::cout.rdbuf();
  std::ostringstream output;
  std::cout.rdbuf(output.rdbuf());
  run();
  std::cout.rdbuf(previous);
  return output.str();
}

static size_t countOccurrences(const std::string &text,
                               const std::string &needle) {
  size_t count = 0;
  size_t position = 0;
  while ((position = text.find(needle, position)) != std::string::npos) {
    ++count;
    position += needle.size();
  }
  return count;
}

static bool test_connect_lines() {
  std::cout << "Testing: frame bus connect lines..." << std::endl;
  bool ok = true;

  const std::string path =
      "/tmp/de_test_connect_log_" + std::to_string(::getpid()) + ".sock";
  ::unlink(path.c_str());
  const int listen_fd = makeListenSocket(path);
  ok &= expect(listen_fd >= 0, "listen socket");
  if (!ok) return false;

  de::tracker::CFrameBusChannelCapture capture;

  std::thread first_server(serveOnce, listen_fd, "cam_bottom", 200);
  bool opened = false;
  const std::string open_output = captureStdout([&] {
    opened = capture.open(path, 64, 48);
  });
  first_server.join();

  ok &= expect(opened, "first connect opens");
  ok &= expect(countOccurrences(open_output, "frame bus connected:") == 1,
               "first connect logs one connect line");
  ok &= expect(open_output.find("cam_bottom") != std::string::npos,
               "first connect logs cam_bottom");
  ok &= expect(open_output.find("64x48") != std::string::npos,
               "first connect logs the served frame size");

  std::thread second_server(serveOnce, listen_fd, "cam_front", -1);
  cv::Mat frame;
  const std::string reconnect_output = captureStdout([&] {
    static_cast<void>(capture.read(frame));
  });

  ok &= expect(countOccurrences(reconnect_output, "frame bus connected:") == 1,
               "reconnect logs one connect line");
  ok &= expect(reconnect_output.find("cam_front") != std::string::npos,
               "reconnect logs cam_front");
  ok &= expect(reconnect_output.find("64x48") != std::string::npos,
               "reconnect logs the served frame size");

  capture.close();
  second_server.join();
  ::close(listen_fd);
  ::unlink(path.c_str());

  std::cout << (ok ? "passed" : "FAILED") << std::endl;
  return ok;
}

int main() {
  bool ok = true;
  ok &= test_connect_lines();

  if (ok) {
    std::cout << std::endl << "ALL TESTS PASSED" << std::endl;
    return 0;
  }
  std::cout << std::endl << "TESTS FAILED" << std::endl;
  return 1;
}
