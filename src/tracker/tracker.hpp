/**
 * @file tracker.hpp
 * @author Mohammad S. Hefny (mohammad.hefny@gmail.com)
 * @brief
 * @version 0.1
 * @date 2022-03-20
 *
 * @copyright Copyright (c) 2022
 *
 */

#ifndef TRACKER_H
#define TRACKER_H

#include <opencv2/opencv.hpp>
#include <opencv2/tracking.hpp>
#include <opencv2/tracking/tracking_legacy.hpp>
#include <chrono>
#include <thread>
#include <atomic>
#include <memory>
#include <mutex>
#include <cstdint>
#include <cstdlib>

#include <opencv2/core/ocl.hpp>

#include "frame_source.hpp" // CFrameSource - the capture seam (GL-0224)

#ifdef DE_ANDROID
#include "video.hpp"   // CFrameBusCapture - the Android frame source (AN-0204)
#endif

#include "camera_orientation.hpp" // DEF_TRACK_ORIENTATION_DEG_* + applyCameraOrientation

// Delay in processing OnTrack by the unit is high, so sending a full rate
// messages is not needed especially that mavlink module has its own timing and
// discards messsages with small timespan. The reason I dont skip the tracking
// process itself is to increase the probability of locking on the object.
constexpr uint16_t FRAMES_TO_SKIP_BETWEEN_MESSAGES = 15;
constexpr uint16_t FRAMES_TO_SKIP_BETWEEN_TRACK_PROCESS = 5;
constexpr int MAX_READ_FAILURES = 50; // ~10 seconds at 200ms sleep
// DE-0279: a feed gap inside this window holds the lock - the phone's
// camera split/merge on an FPV open/close starves the frame bus for
// ~1 s, which is a transition, not a dead camera. Past the window the
// camera counts as gone and the old per-failure STOPPED path applies.
constexpr int64_t FEED_GAP_HOLD_MS = 4000;
// Post-gap re-acquire window: a failed tracker update on the first
// frames after the feed returned holds the last box and reports nothing
// instead of flapping to LOST - the split/merge can shift the exposure
// and scale enough to throw the template off for a few frames.
constexpr int64_t REACQUIRE_HOLD_MS = 1500;
// The pre-seed first-frame read waits this long too, so a rect dragged
// during a split/merge does not die on the same gap.
constexpr int64_t FIRST_FRAME_WAIT_MS = FEED_GAP_HOLD_MS;

typedef struct buffer {
  void *start;
  size_t length;
} BUFFER;

namespace de {
namespace tracker {

enum ENUM_TRACKER_TYPE {
  TRACKER_BOOSTING = 0,
  TRACKER_MIL = 1,
  TRACKER_KCF = 2,
  TRACKER_TLD = 3,
  TRACKER_MEDIANFLOW = 4,
  TRACKER_GOTURN = 5,
  TRACKER_MOSSE = 6,
  TRACKER_CSRT = 7,
};

/**
 * @brief Config sentinel for tracker_algorithm_index: pick the algorithm at
 * startup from total system RAM (CSRT on boards with enough memory, KCF on
 * low-memory boards). Resolved in CTrackerMain, never reaches CTracker.
 */
constexpr int TRACKER_ALGORITHM_AUTO = -1;

class CCallBack_Tracker {
public:
  virtual void onTrack (const float& x, const float& y, const float& width, const float& height, const bool should_skip_message) = 0;
  virtual void onTrackStatusChanged(const int &track) = 0;
  virtual void onCameraOverlayRect(const float &x, const float &y,
                                   const float &width, const float &height) = 0;
  virtual void onCameraOverlayCrosshair(const float &cx, const float &cy,
                                        const float &arm) = 0;
  virtual void onCameraOverlayText(const float &x, const float &y,
                                   const float &text_height, const std::string &text) = 0;
  virtual void onCameraOverlayRemoveRect() = 0;
  virtual void onCameraOverlayRemoveText() = 0;
  virtual void onCameraOverlayRemove() = 0;
};

class CTracker {

public:
  CTracker(CCallBack_Tracker *callback_tracker)
      : m_valid_track(false), m_callback_tracker(callback_tracker),
        m_output_video_path(""), m_output_video_active(false){

                                 };

  ~CTracker() {
    uninit();
    // destroyVirtualVideoDevice(); // Clean up V4L2 resources
  };

public:
  bool init(const enum ENUM_TRACKER_TYPE tracker_type,
            const std::string &video_path,
            const std::string &output_video_device,
            uint16_t frames_to_skip_between_messages,
            uint16_t frame_to_skip_between_track_process,
            int desired_input_width = 0, int desired_input_height = 0,
            bool crosshair = true, bool de_camera_draw = false,
            double max_template_fraction = 0.0,
            bool source_is_frame_bus = false);

  bool uninit();
  void track(const float x, const float y, const float radius);
  void trackRect(const float x, const float y, const float w, const float h);
  void trackRect(const float x, const float y, const float w, const float h, bool is_ai_driven);
  void track2Rect(const float x, const float y, const float w, const float h,
                  const uint64_t session);
  void pause();
  void stop();
  void setCameraDraw(const bool de_camera_draw);
  void setMaxTemplateFraction(const double max_template_fraction);
  const std::string getActiveTracker() {
    return trackerTypes[(int)m_active_tracker];
  };

  bool isTrackingValid() const { return m_valid_track; };

  /**
   * CA-0089: cam_id of the camera the capture source serves now - the
   * de_capture channel reply's id on the frame bus, "" on V4L2, sim and
   * the Android producer bus (the configured cam_id covers them).
   */
  std::string frameSourceCamId() const;



protected:
  /**
   * @brief (Re)create m_tracker/m_legacy_tracker for m_active_tracker.
   * Called once in init() and again on every seeding session: OpenCV
   * trackers (e.g. KCF) cannot be re-initialized in place - init() on a
   * used instance "succeeds" but the next update() throws cv::Exception.
   */
  void createTracker();
  // Capture-thread body of track2Rect; the public wrapper catches cv::Exception
  // so a failed seed/update ends the session instead of aborting the process.
  void track2RectInternal(const float x, const float y, const float w,
                          const float h, const uint64_t session);
  bool getVideoResolution(const std::string &video_device_path,
                          unsigned int &width, unsigned int &height);
  bool initTargetVirtualVideoDevice(const std::string &output_video_device);
  void destroyVirtualVideoDevice();
  bool endTrackingSession();
  void clearCameraOverlayShape();
  /**
   * One fresh BGR frame from the capture source: a V4L2 read on Linux,
   * the newest frame-bus slot on Android (AN-0204). false = empty read;
   * frameSourceLastReadUnrouted() separates an unrouted channel from a
   * producer failure.
   */
  bool readFrame(cv::Mat &frame);

  /**
   * CA-0059: true once after the capture source started serving a
   * different camera - on a de_capture channel socket a route change.
   * The track loop drops the lock then; V4L2, sim and the Android
   * producer bus always return false.
   */
  bool frameSourceRouteChanged();
  bool frameSourceLastReadUnrouted() const;

protected:
  /**
   * output from 0 to 1.0
   * (0,0) top left
   */
  inline float revScaleX(const float &x) const { return (x / m_image_width); };

  inline float revScaleY(const float &y) const { return (y / m_image_height); };

private:
  std::atomic<bool> m_process{false};
  // Bumped on every trackRect/track/stop so a superseded capture session can
  // detect it is stale and exit instead of racing the new thread.
  std::atomic<uint64_t> m_tracking_session{0};
  bool m_valid_track;
  bool m_is_ai_driven_reinit = false;  // Flag to suppress "tracking off" during AI reinitializations

  bool m_islegacy = false;
  // capture source spec: a /dev/video path on Linux, the frame-bus
  // producer socket path on Android (AN-0204) and on Linux when
  // camera.source=framebus (CA-0055)
  std::string m_video_path;
  enum ENUM_TRACKER_TYPE m_active_tracker;
  // List of tracker types in OpenCV 3.4.1
  const std::string trackerTypes[8] = {"BOOSTING",   "MIL",    "KCF",   "TLD",
                                       "MEDIANFLOW", "GOTURN", "MOSSE", "CSRT"};
  cv::Ptr<cv::Tracker> m_tracker;
  cv::Ptr<cv::legacy::Tracker> m_legacy_tracker;

  int m_image_width = 640;
  int m_image_height = 480;

#ifdef DE_ANDROID
  // AN-0204: the frame bus replaces V4L2 on Android - there is no
  // videoio in the NDK OpenCV build and no /dev/video nodes to open.
  CFrameBusCapture m_frame_bus_capture;
#else
  // GL-0224: V4L2 in production, drawn feed frames in the sim build,
  // CFrameSourceBus when camera.source=framebus (CA-0055).
  std::unique_ptr<CFrameSource> m_frame_source;
#endif
  // CA-0055: true when live frames arrive on the frame bus - always on
  // Android, on Linux only when camera.source=framebus is configured.
  // It gates the isOpen() fail-fast check: the bus reconnects inside
  // read(), so "not up yet" is not a dead camera.
  bool m_source_is_frame_bus = false;
  CCallBack_Tracker *m_callback_tracker;

  std::string m_output_video_path;

  bool m_output_video_active = false;
  int m_video_fd = -1;
  int m_yuv_frame_size = 0;

  bool m_virtual_device_opened = false;
  bool m_is_tracking_active_initial = false;

  uint8_t m_tracking_camera_direction = 0;
  uint16_t m_camera_orientation = DEF_TRACK_ORIENTATION_DEG_0;
  bool m_crosshair = true;
  bool m_de_camera_draw = false;
  // Max frame-area fraction a seed box may cover before the tracker's input
  // is downscaled (bounds the CSRT/KCF working set); <=0 disables the cap.
  double m_max_template_fraction = 0.0;
  bool m_overlay_shape_drawn = false;
  bool m_overlay_crosshair_drawn = false;
  bool m_overlay_failure_drawn = false;

  uint32_t m_target_fps = 30;

  BUFFER *m_buffers = nullptr;
  unsigned int m_buffer_count = 0;
  unsigned int m_current_buffer_index = 0;

  // Per-instance tracking thread. stop()/trackRect()/track() are normally
  // called on the bus thread but uninit() runs on the main thread at
  // shutdown; the mutex serializes join/assign on m_framesThread so two
  // callers never join() or move-assign the same joinable thread at once.
  std::mutex m_frames_thread_mutex;
  std::thread m_framesThread;

  uint16_t m_frames_to_skip_between_messages = FRAMES_TO_SKIP_BETWEEN_MESSAGES;
  uint16_t m_frame_to_skip_between_track_process =
      FRAMES_TO_SKIP_BETWEEN_TRACK_PROCESS;
  
  int m_consecutive_read_failures = 0;
  // DE-0279 feed-gap hold: when the current gap started (the hold window
  // is measured from it), until when a failed update still counts as a
  // transition artefact instead of a lost track, and the last tracked
  // box in normalized coords (the reseed source when the feed returns
  // at a new frame size).
  std::chrono::steady_clock::time_point m_feed_gap_since;
  std::chrono::steady_clock::time_point m_reacquire_deadline;
  cv::Rect2d m_last_bbox_norm;
  bool m_have_last_bbox = false;
};

} // namespace tracker
} // namespace de

#endif