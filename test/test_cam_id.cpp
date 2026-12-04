/**
 * @file test_cam_id.cpp
 * @brief CA-0089: the cam_id the tracking messages stamp as `cam`.
 *        A stub de_capture channel server answers the
 *        FrameBusChannelRequest handshake with a reply carrying a
 *        cam_id and a ring memfd:
 *          - servedCamId() reports the reply's cam_id ("" before the
 *            first connect - the field stays absent on the wire);
 *          - a reconnect answered with a different cam_id reports one
 *            route change and serves the new id;
 *          - a reconnect onto the same cam_id (worker restart) is not
 *            a route change;
 *          - a plain CFrameSource names no camera - the configured
 *            cam_id covers it.
 *
 * Build & run:  make -C test && ./test/test_cam_id
 */

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include <cstring>
#include <iostream>
#include <poll.h>
#include <string>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <thread>
#include <unistd.h>

#include "../src/tracker/frame_source.hpp"
#include "../src/tracker/framebus_channel.hpp"

static bool expect(const bool condition, const char *what) {
  if (!condition) {
    std::cerr << "FAILED: " << what << std::endl;
  }
  return condition;
}

// A CFrameSource that names no camera - the V4L2/sim default behind
// "with no cam_id available, the field is absent".
class CNamelessSource : public de::tracker::CFrameSource {
public:
  bool open(const std::string &, int, int) override { return true; }
  bool read(cv::Mat &) override { return false; }
  bool isOpen() const override { return true; }
  void close() override {}
  int frameWidth() const override { return 0; }
  int frameHeight() const override { return 0; }
};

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

// One slot ring in a fresh memfd, geometry the client validates.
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

/**
 * The de_capture manager's side of one channel connection: accept,
 * read the request, answer with a cam_id + ring fd, then hold the
 * socket until the consumer hangs up (that EOF is the producer-gone
 * signal on the bus).
 */
static void serveOnce(const int listen_fd, const std::string cam_id) {
  // bail instead of hanging the test when no consumer ever connects
  struct pollfd pfd { listen_fd, POLLIN, 0 };
  if (::poll(&pfd, 1, 3000) <= 0) return;

  const int conn = ::accept(listen_fd, nullptr, nullptr);
  if (conn < 0) return;

  de::tracker::channel_wire::FrameBusChannelRequest request {};
  size_t got = 0;
  while (got < sizeof(request)) {
    const ssize_t n =
        ::recv(conn, reinterpret_cast<char *>(&request) + got,
               sizeof(request) - got, 0);
    if (n <= 0) {
      ::close(conn);
      return;
    }
    got += static_cast<size_t>(n);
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
  ::close(ring_fd); // the consumer holds its own fd now
  if (!sent) {
    ::close(conn);
    return;
  }

  char buf;
  while (::recv(conn, &buf, 1, 0) > 0) {
  }
  ::close(conn);
}

// Sources that cannot name a camera keep "" - `cam` stays absent.
static bool test_nameless_source() {
  std::cout << "Testing: a nameless frame source reports no cam_id..."
            << std::endl;
  CNamelessSource source;
  const bool ok = expect(source.currentCamId().empty(),
                         "default currentCamId is empty");
  std::cout << (ok ? "passed" : "FAILED") << std::endl;
  return ok;
}

// The channel reply's cam_id is served; a route change swaps it once.
static bool test_channel_cam_id_and_route_change() {
  std::cout << "Testing: channel reply cam_id and the route change..."
            << std::endl;
  bool ok = true;

  const std::string path =
      "/tmp/de_test_cam_id_" + std::to_string(::getpid()) + ".sock";
  ::unlink(path.c_str());
  const int lfd = makeListenSocket(path);
  ok &= expect(lfd >= 0, "listen socket");
  if (!ok) return false;

  de::tracker::CFrameBusChannelClient client;
  ok &= expect(client.servedCamId().empty(),
               "cam_id empty before the first connect");

  std::thread server1(serveOnce, lfd, "cam_bottom");
  ok &= expect(client.connect(path), "connect to cam_bottom");
  ok &= expect(client.servedCamId() == "cam_bottom", "served cam_bottom");
  ok &= expect(!client.consumeRouteChanged(),
               "first connect is not a route change");
  client.close();
  server1.join();

  std::thread server2(serveOnce, lfd, "cam_front");
  ok &= expect(client.connect(path), "reconnect to cam_front");
  ok &= expect(client.servedCamId() == "cam_front", "served cam_front");
  ok &= expect(client.consumeRouteChanged(), "route change reported");
  ok &= expect(!client.consumeRouteChanged(),
               "route change reported only once");
  client.close();
  server2.join();

  // a worker restart serves the same camera: no route change
  std::thread server3(serveOnce, lfd, "cam_front");
  ok &= expect(client.connect(path), "reconnect to same cam_front");
  ok &= expect(client.servedCamId() == "cam_front",
               "served cam_front again");
  ok &= expect(!client.consumeRouteChanged(),
               "same cam_id is not a route change");
  client.close();
  server3.join();

  ::close(lfd);
  ::unlink(path.c_str());
  std::cout << (ok ? "passed" : "FAILED") << std::endl;
  return ok;
}

int main() {
  bool ok = true;
  ok &= test_nameless_source();
  ok &= test_channel_cam_id_and_route_change();

  if (ok) {
    std::cout << std::endl << "ALL TESTS PASSED" << std::endl;
    return 0;
  }
  std::cout << std::endl << "TESTS FAILED" << std::endl;
  return 1;
}
