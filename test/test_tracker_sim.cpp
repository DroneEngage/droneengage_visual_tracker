/**
 * @file test_tracker_sim.cpp
 * @brief standalone tests for the GL-0224 sim frame source
 *        (src/tracker/tracker_sim.cpp): feed messages -> drawn frames ->
 *        a real OpenCV CSRT tracker, the 2 s silence read failure and
 *        the same-seed same-feed byte identity.
 *
 * Build & run:  make -C test && ./test/test_tracker_sim
 */

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>
#include <string>

#include <opencv2/opencv.hpp>
#include <opencv2/tracking.hpp>

#include "../src/tracker/tracker_sim.hpp"

#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)

#define ASSERT_FALSE(condition) ASSERT_TRUE(!(condition))
#define ASSERT_NEAR(v, e, tol) ASSERT_TRUE(std::fabs((v) - (e)) <= (tol))

using de::tracker::CSimFrameSource;
using de::tracker::CTrackerSim;


/// one track_targets message data block: {t_ms, targets:[{trk,cls,box}]}
static Json_de targets_message (const double x, const double y,
                                const double w, const double h)
{
    return Json_de{
        {"t_ms", 0},
        {"targets", Json_de::array({
            {{"trk", "t1"}, {"cls", "person"}, {"box", {x, y, w, h}}}
        })}
    };
}


static double iou (const cv::Rect2d& a, const cv::Rect2d& b)
{
    const double ix = std::max(0.0, std::min(a.x + a.width,  b.x + b.width)  - std::max(a.x, b.x));
    const double iy = std::max(0.0, std::min(a.y + a.height, b.y + b.height) - std::max(a.y, b.y));
    const double inter = ix * iy;
    return inter / (a.area() + b.area() - inter);
}


// a "track_targets" UDP datagram drawn into a frame - the real feed path
static bool test_feed_datagram_draws_frame ()
{
    std::cout << "Testing: a track_targets feed datagram draws a frame..." << std::endl;

    de::sim::context().load(Json_de{{"sim", {
        {"enabled", true}, {"seed", 42}, {"unit", "test_unit"},
        {"feed", {{"port", 49301}}}
    }}});

    CSimFrameSource source;
    ASSERT_TRUE(source.open("", 320, 240));
    CTrackerSim::getInstance().init();

    const std::string datagram =
        R"({"kind":"track_targets","t_ms":0,"data":{"t_ms":0,"targets":[{"trk":"t1","cls":"person","box":[0.1,0.1,0.2,0.2]}]}})";
    const int sock = ::socket(AF_INET, SOCK_DGRAM, 0);
    ASSERT_TRUE(sock >= 0);
    sockaddr_in addr {};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(49301);
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    const ssize_t sent = ::sendto(sock, datagram.data(), datagram.size(), 0,
                                  reinterpret_cast<sockaddr*>(&addr), sizeof(addr));
    ::close(sock);
    ASSERT_TRUE(sent == static_cast<ssize_t>(datagram.size()));

    cv::Mat frame;
    ASSERT_TRUE(source.read(frame));
    ASSERT_FALSE(frame.empty());
    ASSERT_TRUE(frame.cols == 320 && frame.rows == 240);

    CTrackerSim::getInstance().uninit();
    source.close();
    std::cout << "passed" << std::endl;
    return true;
}


// one target moves over 100 frames; CSRT must hold it with IoU > 0.5
static bool test_csrt_holds_moving_target ()
{
    std::cout << "Testing: CSRT holds a moving target over 100 frames..." << std::endl;

    constexpr int W = 640, H = 480;
    CSimFrameSource source;
    ASSERT_TRUE(source.open("", W, H));

    const double bw = 0.15, bh = 0.2;   // 96x96 px on 640x480
    cv::Ptr<cv::Tracker> csrt = cv::TrackerCSRT::create();
    cv::Mat frame;
    cv::Rect tracked;
    double worst_iou = 1.0;

    for (int i = 0; i < 100; ++i)
    {
        const double x = 0.10 + i * 0.003;   // ~2 px/frame, ends x=0.397
        const double y = 0.40;
        source.onTrackTargets(targets_message(x, y, bw, bh));
        ASSERT_TRUE(source.read(frame));

        // same rounding the draw path uses for the normalized box
        const cv::Rect truth(static_cast<int>(std::lround(x * W)),
                             static_cast<int>(std::lround(y * H)),
                             static_cast<int>(std::lround(bw * W)),
                             static_cast<int>(std::lround(bh * H)));
        if (i == 0)
        {
            tracked = truth;
            csrt->init(frame, tracked);
            continue;
        }
        ASSERT_TRUE(csrt->update(frame, tracked));
        const double v = iou(tracked, truth);
        if (v < worst_iou) worst_iou = v;
        if (v <= 0.5)
        {
            std::cerr << "IoU " << v << " below 0.5 at frame " << i << std::endl;
            return false;
        }
    }
    std::cout << "  worst IoU over 100 frames: " << worst_iou << std::endl;

    source.close();
    std::cout << "passed" << std::endl;
    return true;
}


// feed silence: a read must fail after the 2 s timeout
static bool test_read_fails_after_feed_silence ()
{
    std::cout << "Testing: read fails after 2 s of feed silence..." << std::endl;

    CSimFrameSource source;
    ASSERT_TRUE(source.open("", 320, 240));
    source.onTrackTargets(targets_message(0.1, 0.1, 0.2, 0.2));

    cv::Mat frame;
    ASSERT_TRUE(source.read(frame));   // drain the queue

    const auto t0 = std::chrono::steady_clock::now();
    ASSERT_FALSE(source.read(frame));
    const double elapsed =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::cout << "  read failed after " << elapsed << " s" << std::endl;
    ASSERT_TRUE(elapsed >= 1.8 && elapsed <= 3.0);

    source.close();
    std::cout << "passed" << std::endl;
    return true;
}


// same seed + same feed -> byte-identical frames
static bool test_same_seed_same_feed_identical_frames ()
{
    std::cout << "Testing: same seed + same feed give identical frames..." << std::endl;

    CSimFrameSource a, b;
    ASSERT_TRUE(a.open("", 320, 240));
    ASSERT_TRUE(b.open("", 320, 240));

    for (int i = 0; i < 5; ++i)
    {
        const Json_de msg = targets_message(0.10 + i * 0.01, 0.30, 0.15, 0.20);
        a.onTrackTargets(msg);
        b.onTrackTargets(msg);
    }
    for (int i = 0; i < 5; ++i)
    {
        cv::Mat fa, fb;
        ASSERT_TRUE(a.read(fa));
        ASSERT_TRUE(b.read(fb));
        ASSERT_TRUE(fa.size() == fb.size() && fa.type() == fb.type());
        ASSERT_TRUE(std::memcmp(fa.data, fb.data,
                                fa.total() * fa.elemSize()) == 0);
    }

    a.close();
    b.close();
    std::cout << "passed" << std::endl;
    return true;
}


int main ()
{
    bool ok = true;

    ok &= test_feed_datagram_draws_frame();
    ok &= test_csrt_holds_moving_target();
    ok &= test_read_fails_after_feed_silence();
    ok &= test_same_seed_same_feed_identical_frames();

    if (ok)
    {
        std::cout << std::endl << "ALL TESTS PASSED" << std::endl;
        return 0;
    }

    std::cout << std::endl << "TESTS FAILED" << std::endl;
    return 1;
}
