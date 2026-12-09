#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include <atomic>
#include <chrono>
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
#include <vector>

#include "../src/de_common/de_databus/messages.hpp"
#include "../src/tracker/tracker.hpp"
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


struct FakeChannelServerState {
  std::atomic<int> reply_result{-1};
  std::atomic<bool> done{false};
  std::atomic<int> refusal_count{0};
  std::atomic<int> success_count{0};
};

static bool sendFull(const int sock, const void *buffer, const size_t len) {
  const char *src = static_cast<const char *>(buffer);
  size_t sent = 0;
  while (sent < len) {
    const ssize_t count = ::send(sock, src + sent, len - sent, MSG_NOSIGNAL);
    if (count <= 0) return false;
    sent += static_cast<size_t>(count);
  }
  return true;
}

static bool readChannelRequest(const int conn,
                               de::tracker::channel_wire::FrameBusChannelRequest &request) {
  size_t received = 0;
  while (received < sizeof(request)) {
    const ssize_t count =
        ::recv(conn, reinterpret_cast<char *>(&request) + received,
               sizeof(request) - received, 0);
    if (count <= 0) return false;
    received += static_cast<size_t>(count);
  }
  return request.magic == de::tracker::channel_wire::kMagicChannelRequest;
}

static bool commitGrayFrame(const int ring_fd, const size_t shm_bytes,
                            const uint32_t width, const uint32_t height,
                            const uint64_t seq) {
  void *map =
      ::mmap(nullptr, shm_bytes, PROT_READ | PROT_WRITE, MAP_SHARED, ring_fd, 0);
  if (map == MAP_FAILED) return false;

  auto *ring = reinterpret_cast<de::framebus::FrameBusRingHeader *>(map);
  const uint32_t index = static_cast<uint32_t>(seq % ring->slot_count);
  auto *slot = reinterpret_cast<de::framebus::FrameBusSlotHeader *>(
      static_cast<char *>(map) + de::framebus::slotOffset(*ring, index));
  uint8_t *payload = reinterpret_cast<uint8_t *>(slot) +
                     sizeof(de::framebus::FrameBusSlotHeader);
  const uint32_t payload_len = width * height;
  if (payload_len > ring->slot_bytes - sizeof(de::framebus::FrameBusSlotHeader)) {
    ::munmap(map, shm_bytes);
    return false;
  }

  __atomic_store_n(&slot->seq_end, 0, __ATOMIC_RELEASE);
  for (uint32_t y = 0; y < height; ++y) {
    for (uint32_t x = 0; x < width; ++x) {
      payload[y * width + x] = static_cast<uint8_t>((x + y) % 251);
    }
  }
  slot->seq = seq;
  slot->tm_capture = 0;
  slot->width = width;
  slot->height = height;
  slot->format = de::framebus::FRAME_FORMAT_GRAY8;
  slot->stride = width;
  slot->payload_len = payload_len;
  slot->flags = 0;
  __atomic_store_n(&slot->seq_end, seq, __ATOMIC_RELEASE);
  ring->write_seq.store(seq, std::memory_order_release);
  de::framebus::ringWakeConsumers(ring);
  ::munmap(map, shm_bytes);
  return true;
}

static void fakeChannelServerLoop(const int listen_fd,
                                  FakeChannelServerState *state) {
  while (!state->done.load()) {
    struct pollfd listen_poll { listen_fd, POLLIN, 0 };
    const int ready = ::poll(&listen_poll, 1, 50);
    if (ready < 0) break;
    if (ready == 0) continue;

    const int conn = ::accept(listen_fd, nullptr, nullptr);
    if (conn < 0) continue;

    de::tracker::channel_wire::FrameBusChannelRequest request {};
    if (!readChannelRequest(conn, request)) {
      ::close(conn);
      continue;
    }

    const int result = state->reply_result.load();
    if (result < 0) {
      de::tracker::channel_wire::FrameBusChannelReply reply {};
      reply.result = result;
      static_cast<void>(sendFull(conn, &reply, sizeof(reply)));
      ++state->refusal_count;
      ::close(conn);
      continue;
    }

    constexpr uint32_t width = 64;
    constexpr uint32_t height = 48;
    const uint32_t slot_count = 2;
    const uint32_t slot_bytes =
        sizeof(de::framebus::FrameBusSlotHeader) + 4096;
    size_t shm_bytes = 0;
    const int ring_fd = makeRingMemfd(slot_count, slot_bytes, shm_bytes);
    if (ring_fd < 0 || !commitGrayFrame(ring_fd, shm_bytes, width, height, 1)) {
      if (ring_fd >= 0) ::close(ring_fd);
      ::close(conn);
      continue;
    }

    de::tracker::channel_wire::FrameBusChannelReply reply {};
    reply.hello.magic = de::framebus::kMagic;
    reply.hello.version = de::framebus::kVersion;
    reply.hello.slot_count = slot_count;
    reply.hello.slot_bytes = slot_bytes;
    reply.hello.ring_header_bytes = sizeof(de::framebus::FrameBusRingHeader);
    reply.hello.shm_bytes = shm_bytes;
    reply.result = 0;
    reply.width = width;
    reply.height = height;
    reply.format = de::framebus::FRAME_FORMAT_GRAY8;
    reply.fps = 30;
    std::strncpy(reply.cam_id, "cam_test", sizeof(reply.cam_id) - 1);

    if (!sendFull(conn, &reply, sizeof(reply)) || !sendFd(conn, ring_fd)) {
      ::close(ring_fd);
      ::close(conn);
      continue;
    }
    ::close(ring_fd);
    ++state->success_count;

    struct pollfd connection_poll { conn, POLLIN, 0 };
    ::poll(&connection_poll, 1, 250);
    ::close(conn);
  }
}

static bool makeTestSocket(const std::string &path, int &listen_fd) {
  ::unlink(path.c_str());
  listen_fd = makeListenSocket(path);
  return expect(listen_fd >= 0, "listen socket");
}

static void stopFakeServer(std::thread &server,
                           FakeChannelServerState &state,
                           const int listen_fd, const std::string &path) {
  state.done = true;
  if (server.joinable()) server.join();
  ::close(listen_fd);
  ::unlink(path.c_str());
}

static bool test_unrouted_refusal_is_idle() {
  std::cout << "Testing: an unrouted channel is idle input..." << std::endl;
  bool ok = true;

  const std::string path =
      "/tmp/de_test_unrouted_" + std::to_string(::getpid()) + ".sock";
  int listen_fd = -1;
  ok &= makeTestSocket(path, listen_fd);
  if (!ok) return false;

  FakeChannelServerState state;
  state.reply_result = de::tracker::channel_wire::kResultNoRoute;
  std::thread server(fakeChannelServerLoop, listen_fd, &state);

  de::tracker::CFrameBusChannelCapture capture;
  ok &= expect(!capture.open(path, 64, 48), "unrouted open is refused");

  cv::Mat frame;
  ok &= expect(!capture.read(frame), "unrouted read reports no frame");
  ok &= expect(capture.channelUnrouted(),
               "unrouted read keeps the no-route cause");
  ok &= expect(state.refusal_count.load() >= 2,
               "the capture retries the unrouted channel");

  capture.close();
  stopFakeServer(server, state, listen_fd, path);
  std::cout << (ok ? "passed" : "FAILED") << std::endl;
  return ok;
}

static bool test_route_appears_on_same_capture() {
  std::cout << "Testing: the same capture reads when the route appears..."
            << std::endl;
  bool ok = true;

  const std::string path =
      "/tmp/de_test_route_appears_" + std::to_string(::getpid()) + ".sock";
  int listen_fd = -1;
  ok &= makeTestSocket(path, listen_fd);
  if (!ok) return false;

  FakeChannelServerState state;
  state.reply_result = de::tracker::channel_wire::kResultNoRoute;
  std::thread server(fakeChannelServerLoop, listen_fd, &state);

  de::tracker::CFrameBusChannelCapture capture;
  ok &= expect(!capture.open(path, 64, 48), "unrouted open is refused");

  cv::Mat frame;
  bool read_ok = false;
  std::thread reader([&] { read_ok = capture.read(frame); });
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  state.reply_result = 0;
  reader.join();

  ok &= expect(read_ok, "read succeeds after the route appears");
  ok &= expect(!frame.empty(), "the routed frame is not empty");
  if (!frame.empty()) {
    ok &= expect(frame.cols == 64 && frame.rows == 48,
                 "the routed frame has the served size");
  }
  ok &= expect(!capture.channelUnrouted(),
               "a routed read clears the no-route cause");
  ok &= expect(state.success_count.load() == 1,
               "the same capture connected to the new route");

  capture.close();
  stopFakeServer(server, state, listen_fd, path);
  std::cout << (ok ? "passed" : "FAILED") << std::endl;
  return ok;
}

static bool test_dead_routed_producer_is_not_idle() {
  std::cout << "Testing: a dead routed producer is not idle input..."
            << std::endl;
  bool ok = true;

  const std::string path =
      "/tmp/de_test_dead_route_" + std::to_string(::getpid()) + ".sock";
  int listen_fd = -1;
  ok &= makeTestSocket(path, listen_fd);
  if (!ok) return false;

  FakeChannelServerState state;
  state.reply_result = 0;
  std::thread server(fakeChannelServerLoop, listen_fd, &state);

  de::tracker::CFrameBusChannelCapture capture;
  ok &= expect(capture.open(path, 64, 48), "routed open succeeds");
  cv::Mat first_frame;
  ok &= expect(capture.read(first_frame), "the routed producer serves a frame");

  state.reply_result = de::tracker::channel_wire::kResultNoCamera;
  cv::Mat frame;
  ok &= expect(!capture.read(frame), "dead routed producer fails the read");
  ok &= expect(!capture.channelUnrouted(),
               "dead routed producer is not reported as unrouted");

  capture.close();
  stopFakeServer(server, state, listen_fd, path);
  std::cout << (ok ? "passed" : "FAILED") << std::endl;
  return ok;
}


class CTrackerTestCallback : public de::tracker::CCallBack_Tracker {
public:
  void onTrack(const float &, const float &, const float &, const float &,
               const bool) override {
    ++track_calls;
  }
  void onTrackStatusChanged(const int &status) override {
    std::lock_guard<std::mutex> lock(m_statuses_mutex);
    m_statuses.push_back(status);
  }
  void onCameraOverlayRect(const float &, const float &, const float &,
                           const float &) override {}
  void onCameraOverlayCrosshair(const float &, const float &,
                                const float &) override {}
  void onCameraOverlayText(const float &, const float &, const float &,
                           const std::string &) override {}
  void onCameraOverlayRemoveRect() override {}
  void onCameraOverlayRemoveText() override {}
  void onCameraOverlayRemove() override {}

  bool sawStatus(const int wanted) {
    std::lock_guard<std::mutex> lock(m_statuses_mutex);
    for (const int status : m_statuses) {
      if (status == wanted) return true;
    }
    return false;
  }

  std::atomic<int> track_calls{0};

private:
  std::mutex m_statuses_mutex;
  std::vector<int> m_statuses;
};

static bool waitForStatus(CTrackerTestCallback &callback, const int status,
                          const int timeout_ms) {
  const auto deadline = std::chrono::steady_clock::now() +
                        std::chrono::milliseconds(timeout_ms);
  while (std::chrono::steady_clock::now() < deadline) {
    if (callback.sawStatus(status)) return true;
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  return callback.sawStatus(status);
}

static bool test_tracker_waits_for_route_and_seeds() {
  std::cout << "Testing: tracker waits while the channel is unrouted..."
            << std::endl;
  bool ok = true;

  const std::string path =
      "/tmp/de_test_tracker_unrouted_" + std::to_string(::getpid()) + ".sock";
  int listen_fd = -1;
  ok &= makeTestSocket(path, listen_fd);
  if (!ok) return false;

  FakeChannelServerState state;
  state.reply_result = de::tracker::channel_wire::kResultNoRoute;
  std::thread server(fakeChannelServerLoop, listen_fd, &state);

  CTrackerTestCallback callback;
  de::tracker::CTracker tracker(&callback);
  ok &= expect(tracker.init(de::tracker::TRACKER_CSRT, path, "", 15, 5,
                            64, 48, false, false, 0.0, true),
               "tracker opens the frame bus source");

  tracker.trackRect(0.40f, 0.40f, 0.15f, 0.20f);
  std::this_thread::sleep_for(std::chrono::milliseconds(4800));
  state.reply_result = 0;

  ok &= expect(waitForStatus(callback,
                             TrackingTarget_STATUS_TRACKING_DETECTED, 2500),
               "the first routed frame seeds the same tracking session");

  tracker.stop();
  tracker.uninit();
  stopFakeServer(server, state, listen_fd, path);
  std::cout << (ok ? "passed" : "FAILED") << std::endl;
  return ok;
}

int main() {
  bool ok = true;
  ok &= test_connect_lines();
  ok &= test_unrouted_refusal_is_idle();
  ok &= test_route_appears_on_same_capture();
  ok &= test_dead_routed_producer_is_not_idle();
  ok &= test_tracker_waits_for_route_and_seeds();

  if (ok) {
    std::cout << std::endl << "ALL TESTS PASSED" << std::endl;
    return 0;
  }
  std::cout << std::endl << "TESTS FAILED" << std::endl;
  return 1;
}
