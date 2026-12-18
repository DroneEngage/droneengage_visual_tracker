/**
 * @file test_tracker_hold.cpp
 * @brief DE-0279: the feed-gap hold. A real CTracker (built with
 *        DE_SIM_BUILD so its frame source is CSimFrameSource) is starved
 *        inside FEED_GAP_HOLD_MS, fed again, and starved past the window:
 *          - a ~3 s feed silence must not emit LOST or STOPPED;
 *          - on resume the tracker keeps the same lock, no new user rect;
 *          - silence past FEED_GAP_HOLD_MS still reports STOPPED;
 *          - a rect dragged while the feed is down seeds on the retry.
 *
 * The sim source fails a read after 2 s of feed silence, so each failed
 * read costs ~2 s here; the hold window is wall-clock, not read count.
 *
 * Build & run:  make -C test && ./test/test_tracker_hold
 */

#include <atomic>
#include <chrono>
#include <cstring>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/opencv.hpp>

#include "../src/de_common/de_databus/messages.hpp"
#include "../src/de_common/helpers/json_nlohmann.hpp"
#include "../src/tracker/tracker.hpp"
#include "../src/tracker/tracker_sim.hpp"

#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)

#define ASSERT_FALSE(condition) ASSERT_TRUE(!(condition))

using de::tracker::CSimFrameSource;
using de::tracker::CTracker;
using de::tracker::TRACKER_CSRT;

class CTestCallback : public de::tracker::CCallBack_Tracker {
public:
  std::atomic<int> track_calls{0};
  std::atomic<int> last_status{-1};

  void onTrack(const float &, const float &, const float &, const float &,
               const bool) override {
    ++track_calls;
  }
  void onTrackStatusChanged(const int &status) override {
    last_status = status;
    std::lock_guard<std::mutex> lock(m_statuses_mutex);
    m_statuses.push_back(status);
    std::cout << "[cb] onTrackStatusChanged=" << status << std::endl;
  }
  void onCameraOverlayRect(const float &, const float &, const float &,
                           const float &) override {
    recordOverlay("rect");
  }
  void onCameraOverlayCrosshair(const float &, const float &,
                                const float &) override {
    recordOverlay("crosshair");
  }
  void onCameraOverlayText(const float &, const float &, const float &,
                           const std::string &) override {
    recordOverlay("text");
  }
  void onCameraOverlayRemoveRect() override { recordOverlay("remove_rect"); }
  void onCameraOverlayRemoveText() override { recordOverlay("remove_text"); }
  void onCameraOverlayRemove() override { recordOverlay("remove"); }

  bool sawStatus(const int wanted) {
    std::lock_guard<std::mutex> lock(m_statuses_mutex);
    for (const int s : m_statuses) {
      if (s == wanted) return true;
    }
    return false;
  }

  size_t overlayEventCount() {
    std::lock_guard<std::mutex> lock(m_statuses_mutex);
    return m_overlay_events.size();
  }

  size_t overlayEventCount(const std::string &wanted) {
    std::lock_guard<std::mutex> lock(m_statuses_mutex);
    size_t count = 0;
    for (const std::string &event : m_overlay_events) {
      if (event == wanted) ++count;
    }
    return count;
  }

  std::string lastOverlayEvent() {
    std::lock_guard<std::mutex> lock(m_statuses_mutex);
    if (m_overlay_events.empty()) return "";
    return m_overlay_events.back();
  }

private:
  void recordOverlay(const std::string &event) {
    std::lock_guard<std::mutex> lock(m_statuses_mutex);
    m_overlay_events.push_back(event);
  }

  std::mutex m_statuses_mutex;
  std::vector<int> m_statuses;
  std::vector<std::string> m_overlay_events;
};

// Pushes one track_targets frame every 60 ms while running - the feed
// that plays the camera side of the split/merge gap.
class CFeeder {
public:
  void run() {
    while (!m_done) {
      if (m_running) {
        CSimFrameSource::pushTargets(Json_de{
            {"t_ms", 0},
            {"targets", Json_de::array({{{"trk", "t1"},
                                        {"cls", "person"},
                                        {"box", {0.40, 0.40, 0.15, 0.20}}}})}});
        ++m_frames_pushed;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(60));
    }
  }

  std::atomic<bool> m_running{false};
  std::atomic<bool> m_done{false};
  std::atomic<int> m_frames_pushed{0};
};

static void sleep_ms(const int ms) {
  std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}

static bool waitForPushedFrames(CFeeder &feeder, const int frame_target,
                                const int timeout_ms) {
  const auto deadline = std::chrono::steady_clock::now() +
                        std::chrono::milliseconds(timeout_ms);
  while (std::chrono::steady_clock::now() < deadline) {
    if (feeder.m_frames_pushed >= frame_target) return true;
    sleep_ms(20);
  }
  return feeder.m_frames_pushed >= frame_target;
}

// A gap inside FEED_GAP_HOLD_MS holds the lock; the same target is
// re-acquired on resume without a new user rect.
static bool test_feed_gap_holds_lock() {
  std::cout << "Testing: a feed gap inside the hold window keeps the lock..."
            << std::endl;

  CTestCallback cb;
  CTracker tracker(&cb);
  ASSERT_TRUE(tracker.init(TRACKER_CSRT, "sim", "", 15, 5, 640, 480, false,
                           false, 0.0));

  CFeeder feeder;
  std::thread feed_thread(&CFeeder::run, &feeder);
  feeder.m_running = true;

  tracker.trackRect(0.40f, 0.40f, 0.15f, 0.20f);
  sleep_ms(2500);
  ASSERT_TRUE(cb.last_status == TrackingTarget_STATUS_TRACKING_DETECTED);
  ASSERT_TRUE(cb.track_calls > 0);

  // The split/merge gap: no frames for ~3 s, inside the 4 s window.
  feeder.m_running = false;
  sleep_ms(3000);
  ASSERT_TRUE(cb.last_status == TrackingTarget_STATUS_TRACKING_DETECTED);
  ASSERT_FALSE(cb.sawStatus(TrackingTarget_STATUS_TRACKING_LOST));
  ASSERT_FALSE(cb.sawStatus(TrackingTarget_STATUS_TRACKING_STOPPED));
  const int calls_at_gap = cb.track_calls.load();

  // The merge back: frames return, the same lock keeps tracking.
  feeder.m_running = true;
  sleep_ms(1800);
  ASSERT_TRUE(cb.track_calls > calls_at_gap);
  ASSERT_TRUE(cb.last_status == TrackingTarget_STATUS_TRACKING_DETECTED);
  ASSERT_FALSE(cb.sawStatus(TrackingTarget_STATUS_TRACKING_LOST));

  feeder.m_done = true;
  feed_thread.join();
  tracker.stop();
  tracker.uninit();
  std::cout << "passed" << std::endl;
  return true;
}

// Silence past FEED_GAP_HOLD_MS is a dead camera: STOPPED lands as before.
static bool test_dead_camera_still_stops() {
  std::cout << "Testing: a feed gap past the hold window still stops..."
            << std::endl;

  CTestCallback cb;
  CTracker tracker(&cb);
  ASSERT_TRUE(tracker.init(TRACKER_CSRT, "sim", "", 15, 5, 640, 480, false,
                           false, 0.0));

  CFeeder feeder;
  std::thread feed_thread(&CFeeder::run, &feeder);
  feeder.m_running = true;

  tracker.trackRect(0.40f, 0.40f, 0.15f, 0.20f);
  sleep_ms(2500);
  ASSERT_TRUE(cb.last_status == TrackingTarget_STATUS_TRACKING_DETECTED);

  feeder.m_running = false;
  sleep_ms(8000);   // 2 s read latency + the 4 s window + margin
  ASSERT_TRUE(cb.sawStatus(TrackingTarget_STATUS_TRACKING_STOPPED));

  feeder.m_done = true;
  feed_thread.join();
  tracker.stop();
  tracker.uninit();
  std::cout << "passed" << std::endl;
  return true;
}

// A rect dragged while the feed is down seeds on the first-frame retry.
static bool test_rect_during_gap_seeds() {
  std::cout << "Testing: a rect dragged during a feed gap still seeds..."
            << std::endl;

  CTestCallback cb;
  CTracker tracker(&cb);
  ASSERT_TRUE(tracker.init(TRACKER_CSRT, "sim", "", 15, 5, 640, 480, false,
                           false, 0.0));

  CFeeder feeder;
  std::thread feed_thread(&CFeeder::run, &feeder);
  // Feed starts silent for 3 s: the first-frame read times out once, then
  // the retry takes the next frame inside FIRST_FRAME_WAIT_MS.
  tracker.trackRect(0.40f, 0.40f, 0.15f, 0.20f);
  sleep_ms(3000);
  feeder.m_running = true;
  sleep_ms(2500);
  ASSERT_TRUE(cb.last_status == TrackingTarget_STATUS_TRACKING_DETECTED);
  ASSERT_TRUE(cb.track_calls > 0);

  feeder.m_done = true;
  feed_thread.join();
  tracker.stop();
  tracker.uninit();
  std::cout << "passed" << std::endl;
  return true;
}

// PAUSE ends the capture session before the overlay clear, so no rect,
// crosshair or failure text can land after the remove. A later rect starts
// a fresh session and draws again.
static bool test_pause_clears_overlay_and_retracks() {
  std::cout << "Testing: pause clears the overlay and a new rect retracks..."
            << std::endl;

  CTestCallback cb;
  CTracker tracker(&cb);
  ASSERT_TRUE(tracker.init(TRACKER_CSRT, "sim", "", 15, 5, 640, 480, true,
                           true, 0.0));

  CFeeder feeder;
  std::thread feed_thread(&CFeeder::run, &feeder);
  feeder.m_running = true;

  tracker.trackRect(0.40f, 0.40f, 0.15f, 0.20f);
  sleep_ms(2500);
  ASSERT_TRUE(cb.last_status == TrackingTarget_STATUS_TRACKING_DETECTED);
  ASSERT_TRUE(cb.track_calls > 0);
  ASSERT_TRUE(cb.overlayEventCount("rect") > 0);
  ASSERT_TRUE(cb.overlayEventCount("crosshair") > 0);

  tracker.pause();
  ASSERT_TRUE(cb.lastOverlayEvent() == "remove");
  ASSERT_TRUE(cb.sawStatus(TrackingTarget_STATUS_TRACKING_STOPPED));
  const size_t overlay_events_at_pause = cb.overlayEventCount();
  const int frames_at_pause = feeder.m_frames_pushed.load();

  ASSERT_TRUE(waitForPushedFrames(feeder, frames_at_pause + 30, 3000));
  ASSERT_TRUE(cb.overlayEventCount() == overlay_events_at_pause);
  ASSERT_TRUE(cb.lastOverlayEvent() == "remove");

  const size_t rect_events_at_pause = cb.overlayEventCount("rect");
  const int track_calls_at_pause = cb.track_calls.load();
  tracker.trackRect(0.38f, 0.38f, 0.18f, 0.22f);
  sleep_ms(2500);
  ASSERT_TRUE(cb.last_status == TrackingTarget_STATUS_TRACKING_DETECTED);
  ASSERT_TRUE(cb.track_calls > track_calls_at_pause);
  ASSERT_TRUE(cb.overlayEventCount("rect") > rect_events_at_pause);

  feeder.m_done = true;
  feed_thread.join();
  tracker.stop();
  tracker.uninit();
  std::cout << "passed" << std::endl;
  return true;
}

int main() {
  de::sim::context().load(Json_de{{"sim",
                                   {{"enabled", true},
                                    {"seed", 42},
                                    {"unit", "test_unit"},
                                    {"feed", {{"port", 49304}}}}}});

  bool ok = true;
  ok &= test_feed_gap_holds_lock();
  ok &= test_dead_camera_still_stops();
  ok &= test_rect_during_gap_seeds();
  ok &= test_pause_clears_overlay_and_retracks();

  if (ok) {
    std::cout << std::endl << "ALL TESTS PASSED" << std::endl;
    return 0;
  }
  std::cout << std::endl << "TESTS FAILED" << std::endl;
  return 1;
}
