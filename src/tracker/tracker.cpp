#include <algorithm> // For std::clamp
#include <chrono>    // For high-resolution timing
#include <cmath>     // For std::sqrt
#include <cstdlib>   // For setenv
#include <errno.h>
#include <opencv2/core/ocl.hpp>
#include <opencv2/opencv.hpp>
#include <opencv2/tracking.hpp>
#include <sys/mman.h> // For mmap, munmap, PROT_READ, PROT_WRITE, MAP_SHARED, MAP_FAILED
#include <thread> // For std::this_thread::sleep_for

#include "../de_common/helpers/colors.hpp"
#include "../de_common/de_platform/de_sim_gate.hpp"
#include "../de_common/helpers/helpers.hpp"
#include "tracker.hpp"
#include "video.hpp"

#if DE_SIM_BUILD
#include "tracker_sim.hpp" // CSimFrameSource - the sim frame source (GL-0224)
#endif

// Headers for V4L2
#include "../de_common/de_databus/messages.hpp"
#include <fcntl.h>
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <unistd.h>
using namespace de::tracker;

// Original rule intent: FRAMES_TO_SKIP_BETWEEN_MESSAGES >
// FRAMES_TO_SKIP_BETWEEN_TRACK_PROCESS
static_assert(FRAMES_TO_SKIP_BETWEEN_MESSAGES >
                  FRAMES_TO_SKIP_BETWEEN_TRACK_PROCESS,
              "FRAMES_TO_SKIP_BETWEEN_MESSAGES must be greater than "
              "FRAMES_TO_SKIP_BETWEEN_TRACK_PROCESS");

bool CTracker::initTargetVirtualVideoDevice(
    const std::string &output_video_device) {
  m_virtual_device_opened = false;

#if defined(DE_ANDROID) || DE_SIM_BUILD
  // AN-0204/GL-0224: no v4l2loopback on the phone and none in a sim run
  // either - the tracked frame stays in-process, nothing is written to
  // an output device.
  (void)output_video_device;
  m_output_video_active = false;
  return true;
#else
  if (output_video_device != std::string("")) {
    m_output_video_path = output_video_device;
    m_output_video_active = true;
  } else {
    m_output_video_active = false;
    // not an error
    return true;
  }

  cv::Mat frame;
  readFrame(frame);
  cv::Mat yuv_frame;
  if (!frame.empty()) {
    cv::cvtColor(frame, yuv_frame, cv::COLOR_BGR2YUV_I420);
  }

  // Open the virtual video device
  m_video_fd = open(m_output_video_path.c_str(), O_RDWR | O_NONBLOCK);

  std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_
            << "Video Output:" << _LOG_CONSOLE_BOLD_TEXT << m_output_video_path
            << _NORMAL_CONSOLE_TEXT_ << std::endl;

  if (m_video_fd < 0) {
    std::cout << "Error: Could not open virtual video device "
              << m_output_video_path << ": " << strerror(errno) << std::endl;
    return false;
  }

  std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_
            << "Successfully opened virtual video device: "
            << _LOG_CONSOLE_BOLD_TEXT << m_output_video_path
            << _NORMAL_CONSOLE_TEXT_ << std::endl;

  struct v4l2_format fmt = {0};
  fmt.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
  fmt.fmt.pix.width = m_image_width;
  fmt.fmt.pix.height = m_image_height;
  fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_YUV420;
  fmt.fmt.pix.field = V4L2_FIELD_NONE;
  fmt.fmt.pix.bytesperline = m_image_width;
  fmt.fmt.pix.sizeimage = (m_image_width * m_image_height * 3) / 2;

  if (CVideo::xioctl(m_video_fd, VIDIOC_S_FMT, &fmt) < 0) {
    std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Failed to set video format on "
              << _INFO_CONSOLE_BOLD_TEXT << m_output_video_path << " "
              << strerror(errno) << _NORMAL_CONSOLE_TEXT_ << std::endl;
    close(m_video_fd);
    return false;
  }

  std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "Successfully set format for "
            << m_output_video_path << ":" << _INFO_CONSOLE_BOLD_TEXT
            << fmt.fmt.pix.width << _LOG_CONSOLE_BOLD_TEXT << "x"
            << _INFO_CONSOLE_BOLD_TEXT << fmt.fmt.pix.height
            << _LOG_CONSOLE_BOLD_TEXT << " pixformat YUV420"
            << _NORMAL_CONSOLE_TEXT_ << std::endl;

  // We are using the simple non-blocking write() path for streaming.
  // No need to request or mmap V4L2 buffers in this mode.

  // Compute YUV frame size for I420
  m_yuv_frame_size = m_image_width * m_image_height * 3 / 2;

  m_virtual_device_opened = true;
  return true;
#endif
}

void CTracker::createTracker() {
  switch (m_active_tracker) {
  case ENUM_TRACKER_TYPE::TRACKER_BOOSTING:
    m_islegacy = true;
    m_legacy_tracker = cv::legacy::TrackerBoosting::create();
    break;

  case ENUM_TRACKER_TYPE::TRACKER_MIL:
    m_islegacy = false;
    m_tracker = cv::TrackerMIL::create();
    break;

  case ENUM_TRACKER_TYPE::TRACKER_KCF:
    m_islegacy = false;
    m_tracker = cv::TrackerKCF::create();
    break;

  case ENUM_TRACKER_TYPE::TRACKER_TLD:
    m_islegacy = true;
    m_legacy_tracker = cv::legacy::TrackerTLD::create();
    break;

  case ENUM_TRACKER_TYPE::TRACKER_MEDIANFLOW:
    m_islegacy = true;
    m_legacy_tracker = cv::legacy::TrackerMedianFlow::create();
    break;

  case ENUM_TRACKER_TYPE::TRACKER_GOTURN:
    m_islegacy = false;
    // m_tracker = cv::TrackerGOTURN::create();
    break;

  case ENUM_TRACKER_TYPE::TRACKER_MOSSE:
    // m_tracker = cv::TrackerMOSSE::create();
    break;

  case ENUM_TRACKER_TYPE::TRACKER_CSRT:
    m_islegacy = false;
    m_tracker = cv::TrackerCSRT::create();
    break;
  }
}

bool CTracker::init(const enum ENUM_TRACKER_TYPE tracker_type,
                    const std::string &video_path,
                    const std::string &output_video_device,
                    uint16_t frames_to_skip_between_messages,
                    uint16_t frame_to_skip_between_track_process,
                    int desired_input_width, int desired_input_height,
                    bool crosshair, bool de_camera_draw,
                    double max_template_fraction,
                    bool source_is_frame_bus) {

  // Enable OpenCV OpenCL acceleration if available for operations like cvtColor
  cv::ocl::setUseOpenCL(true);

  if (frames_to_skip_between_messages < frame_to_skip_between_track_process) {
    std::cout << _ERROR_CONSOLE_BOLD_TEXT_
              << "FATAL ERROR:" << _INFO_CONSOLE_TEXT
              << " frames_to_skip_between_messages should be larger than "
                 "frame_to_skip_between_track_process. "
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    return false;
  }

  m_frames_to_skip_between_messages = frames_to_skip_between_messages;
  m_frame_to_skip_between_track_process = frame_to_skip_between_track_process;
  m_crosshair = crosshair;
  m_de_camera_draw = de_camera_draw;
  m_max_template_fraction = max_template_fraction;

  m_process = false;
  m_active_tracker = tracker_type;
  createTracker();

  m_video_path = video_path;

#ifdef DE_ANDROID
  m_source_is_frame_bus = true;
  // AN-0204: the frame bus replaces V4L2 - video_path carries the
  // producer socket. A failed connect is not fatal: the bus comes up
  // with the unit and ordering is not guaranteed, so read() keeps
  // retrying like a re-created v4l2loopback device on Linux.
  m_frame_bus_capture.setExpectedSize(desired_input_width, desired_input_height);
  std::cout << _INFO_CONSOLE_TEXT << "Connecting to frame bus: " << _LOG_CONSOLE_BOLD_TEXT
            << video_path << _NORMAL_CONSOLE_TEXT_ << std::endl;
  if (!m_frame_bus_capture.open(video_path))
  {
    std::cout << _LOG_CONSOLE_BOLD_TEXT << "frame bus not reachable yet - capture loop will retry"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
  }

  // m_image_width/m_image_height seed the normalized-coordinate math
  // before the first frame arrives; track2RectInternal corrects them
  // from the real frame then.
  if (desired_input_width > 0 && desired_input_height > 0) {
    m_image_width = desired_input_width;
    m_image_height = desired_input_height;
  }
#else
  m_source_is_frame_bus = source_is_frame_bus;
  // GL-0224: the capture source lives behind CFrameSource - V4L2 in
  // production, drawn feed frames in the sim build, the frame bus when
  // camera.source=framebus (CA-0055). The V4L2 open and property code
  // moved into frame_source_v4l2.cpp unchanged.
#if DE_SIM_BUILD
  m_frame_source = std::make_unique<CSimFrameSource>();
#else
  if (m_source_is_frame_bus) {
    m_frame_source = std::make_unique<CFrameSourceBus>();
  } else {
    m_frame_source = std::make_unique<CFrameSourceV4L2>();
  }
#endif
  if (!m_frame_source->open(video_path, desired_input_width,
                            desired_input_height)) {
    return false;
  }

  m_image_width = m_frame_source->frameWidth();
  m_image_height = m_frame_source->frameHeight();
#endif

  // --- V4L2 Output Device Initialization ---
  // (no-op on Android and in sim builds - neither has an output device)
  if (!initTargetVirtualVideoDevice(output_video_device)) {
#ifndef DE_ANDROID
    m_frame_source->close();
#endif
    return false;
  }

  std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "Tracker:" << getActiveTracker()
            << _SUCCESS_CONSOLE_TEXT_ << " has been initialized."
            << _NORMAL_CONSOLE_TEXT_ << std::endl;

  return true;
}
bool CTracker::readFrame(cv::Mat &frame) {
#ifdef DE_ANDROID
  // AN-0204: the newest frame-bus slot as a BGR frame; false on timeout
  // - the caller counts consecutive failures like empty V4L2 reads.
  return m_frame_bus_capture.read(frame);
#else
  return m_frame_source->read(frame);
#endif
}

bool CTracker::frameSourceRouteChanged() {
#ifdef DE_ANDROID
  // the Android producer bus has no channel routes - same producer always
  return false;
#else
  return m_frame_source ? m_frame_source->consumeRouteChanged() : false;
#endif
}

bool CTracker::frameSourceLastReadUnrouted() const {
#ifdef DE_ANDROID
  return false;
#else
  return m_frame_source ? m_frame_source->lastReadUnrouted() : false;
#endif
}

std::string CTracker::frameSourceCamId() const {
#ifdef DE_ANDROID
  // the Android producer bus handshake carries no cam_id
  return "";
#else
  return m_frame_source ? m_frame_source->currentCamId() : std::string();
#endif
}

void CTracker::destroyVirtualVideoDevice() {
  if (m_buffers) // Only proceed if m_buffers was allocated
  {
    for (unsigned int i = 0; i < m_buffer_count; ++i) {
      if (m_buffers[i].start != MAP_FAILED && m_buffers[i].start != nullptr) {
        if (munmap(m_buffers[i].start, m_buffers[i].length) == -1) {
          std::cerr << "Error: Failed to munmap buffer " << i << ": "
                    << strerror(errno) << std::endl;
          // Log the error but continue to try and unmap other buffers
        }
      }
    }
    delete[] m_buffers;
    m_buffers = nullptr; // Prevent dangling pointer and double deallocation
    m_buffer_count = 0;
  }

  if (m_video_fd != -1) // Close file descriptor if it's open
  {
    close(m_video_fd);
    m_video_fd = -1; // Indicate file descriptor is closed
    std::cout << "Virtual video device closed." << std::endl;
  }
  m_virtual_device_opened = false;
}
bool CTracker::uninit() {
  stop();

  // Release input capture safely
#ifdef DE_ANDROID
  m_frame_bus_capture.close();
#else
  if (m_frame_source) {
    m_frame_source->close();
  }
#endif

  // Close and cleanup virtual output device if opened
  if (m_virtual_device_opened || m_video_fd != -1 || m_buffers != nullptr) {
    destroyVirtualVideoDevice();
  }

  return true;
}

void CTracker::setCameraDraw(const bool de_camera_draw) {
  if (!de_camera_draw) {
    clearCameraOverlayShape();
  }
  m_de_camera_draw = de_camera_draw;
}

void CTracker::setMaxTemplateFraction(const double max_template_fraction) {
  m_max_template_fraction = max_template_fraction;
}

void CTracker::clearCameraOverlayShape() {
  if ((m_overlay_shape_drawn || m_overlay_crosshair_drawn ||
       m_overlay_failure_drawn) &&
      m_callback_tracker != nullptr) {
    m_callback_tracker->onCameraOverlayRemove();
    m_overlay_shape_drawn = false;
    m_overlay_crosshair_drawn = false;
    m_overlay_failure_drawn = false;
  }
}

bool CTracker::endTrackingSession() {
  // m_process only becomes true inside track2Rect after the first frame is
  // read, so gating on it alone lets a session still in its pre-start window
  // keep a live joinable thread - which then gets move-assigned over by the
  // next trackRect (std::terminate) or races the new session on the shared
  // capture/tracker objects. Gate on joinable() instead.
  bool had_session;
  {
    std::lock_guard<std::mutex> lock(m_frames_thread_mutex);
    had_session = m_process || m_framesThread.joinable();
    m_process = false;
    ++m_tracking_session;  // invalidate any in-flight session
    m_valid_track = false;

    if (m_framesThread.joinable())
      m_framesThread.join();
    m_is_tracking_active_initial = false;
  }
  return had_session;
}

void CTracker::pause() {
  endTrackingSession();
  clearCameraOverlayShape();

  if (m_callback_tracker != nullptr) {
    m_callback_tracker->onTrackStatusChanged(
        TrackingTarget_STATUS_TRACKING_STOPPED);
  }
}

void CTracker::stop() {
  const bool had_session = endTrackingSession();

  if (had_session && m_callback_tracker != nullptr) {
    m_callback_tracker->onTrackStatusChanged(
        TrackingTarget_STATUS_TRACKING_STOPPED);
  }

  clearCameraOverlayShape();
}

void CTracker::trackRect(const float x, const float y, const float w,
                         const float h) {
  trackRect(x, y, w, h, false);  // Default: not AI-driven
}

void CTracker::trackRect(const float x, const float y, const float w,
                         const float h, bool is_ai_driven) {
  m_valid_track = false;
  m_consecutive_read_failures = 0;  // Reset failure counter for new tracking session
  
  // Set AI-driven flag for this tracking session
  m_is_ai_driven_reinit = is_ai_driven;

  std::cout << _INFO_CONSOLE_BOLD_TEXT << "X:" << _LOG_CONSOLE_TEXT
            << std::to_string(x) << _INFO_CONSOLE_BOLD_TEXT
            << ",Y:" << _LOG_CONSOLE_TEXT << std::to_string(y)
            << _INFO_CONSOLE_BOLD_TEXT << ",W:" << _LOG_CONSOLE_TEXT
            << std::to_string(w) << ",H:" << _LOG_CONSOLE_TEXT
            << std::to_string(h) << (is_ai_driven ? " (AI-driven)" : " (manual)") 
            << _NORMAL_CONSOLE_TEXT_ << std::endl;

  if (m_video_path == std::string("")) {
    // TODO: send error message.
    return;
  }

  // Never move-assign over a joinable thread: the previous session may still
  // be blocked in its pre-start window (camera open / first-frame read) where
  // m_process is false, so join it before starting the new session.
  {
    std::lock_guard<std::mutex> lock(m_frames_thread_mutex);
    m_process = false;
    const uint64_t session = ++m_tracking_session;
    if (m_framesThread.joinable())
      m_framesThread.join();

    m_framesThread = std::thread(
        [x, y, w, h, session, this]() { this->track2Rect(x, y, w, h, session); });
  }
}

void CTracker::track(const float x, const float y, const float radius) {
  m_valid_track = false;
  m_consecutive_read_failures = 0;  // Reset failure counter for new tracking session

  std::cout << _INFO_CONSOLE_BOLD_TEXT << "X:" << _LOG_CONSOLE_TEXT
            << std::to_string(x) << _INFO_CONSOLE_BOLD_TEXT
            << ",Y:" << _LOG_CONSOLE_TEXT << std::to_string(y)
            << _INFO_CONSOLE_BOLD_TEXT << ",R:" << _LOG_CONSOLE_TEXT
            << std::to_string(radius) << _NORMAL_CONSOLE_TEXT_ << std::endl;

  if (m_video_path == std::string("")) {
    // TODO: send error message.
    return;
  }

  {
    std::lock_guard<std::mutex> lock(m_frames_thread_mutex);
    m_process = false;
    const uint64_t session = ++m_tracking_session;
    if (m_framesThread.joinable())
      m_framesThread.join();

    m_framesThread = std::thread([x, y, radius, session, this]() {
      this->track2Rect(x, y, radius, radius, session);
    });
  }
}

void CTracker::track2Rect(const float x, const float y, const float w,
                          const float h, const uint64_t session) {
  // A cv::Exception escaping the capture thread is std::terminate -> SIGABRT:
  // a bad frame or a failed seed must end the session, never the process.
  try {
    track2RectInternal(x, y, w, h, session);
  } catch (const std::exception &e) {
    std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "ERROR:" << _INFO_CONSOLE_TEXT
              << " tracking session aborted: " << _ERROR_CONSOLE_TEXT_
              << e.what() << _NORMAL_CONSOLE_TEXT_ << std::endl;
    if (m_tracking_session == session && m_callback_tracker != nullptr) {
      m_callback_tracker->onTrackStatusChanged(
          TrackingTarget_STATUS_TRACKING_STOPPED);
    }
  }
}

void CTracker::track2RectInternal(const float x, const float y, const float w,
                                  const float h, const uint64_t session) {
  if (m_tracking_session != session)
    return;  // superseded before this thread ran

  // Pre-allocate Mats to avoid re-allocations in the loop
  // 'frame' will store the captured video frame (BGR)
  // 'yuv_frame' will store the converted YUV frame for streaming
  // 'track_frame' holds the downscaled copy the tracker backend works on
  // when the template cap is active (unused at scale 1.0)
  cv::Mat frame;
  cv::Mat yuv_frame;
  cv::Mat track_frame;

  // --- Frame Rate Control Variables ---
  const std::chrono::milliseconds target_frame_time_ms(1000 / m_target_fps);

  // --- Initial Setup and Validation ---
#ifndef DE_ANDROID
  if (!m_source_is_frame_bus && !m_frame_source->isOpen()) {
    std::cerr << _ERROR_CONSOLE_BOLD_TEXT_
              << "FATAL ERROR:" << _INFO_CONSOLE_TEXT
              << " could not open camera at " << _ERROR_CONSOLE_TEXT_
              << m_video_path << _NORMAL_CONSOLE_TEXT_ << std::endl;
    return;
  }
#endif
  // On the frame bus the client reconnects inside readFrame(), so a
  // source that is not up yet is handled by the read path (AN-0204,
  // CA-0055).

  // Capture the first frame to get dimensions. This only needs to happen once.
  // DE-0279: a rect dragged while the feed is mid split/merge waits out
  // the same hold window before giving up - the gap is a transition,
  // not a dead camera.
  std::chrono::steady_clock::time_point first_frame_deadline =
      std::chrono::steady_clock::now() +
      std::chrono::milliseconds(FIRST_FRAME_WAIT_MS);
  bool unrouted_idle_logged = false;
  readFrame(frame);
  while (frame.empty() && m_tracking_session == session) {
    const std::chrono::steady_clock::time_point now =
        std::chrono::steady_clock::now();
    if (frameSourceLastReadUnrouted()) {
      first_frame_deadline =
          now + std::chrono::milliseconds(FIRST_FRAME_WAIT_MS);
      if (!unrouted_idle_logged) {
        unrouted_idle_logged = true;
        std::cout << _INFO_CONSOLE_BOLD_TEXT
                  << "frame bus channel has no route - tracker idle"
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
      }
    }
    if (now >= first_frame_deadline)
      break;
    wait_time_nsec(0, 200000000);
    readFrame(frame);
  }
  if (m_tracking_session != session)
    return;  // superseded while blocked on the first-frame read
  if (frame.empty()) {
    std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "ERROR:" << _INFO_CONSOLE_TEXT
              << " First frame is empty from " << _ERROR_CONSOLE_TEXT_
              << m_video_path << _NORMAL_CONSOLE_TEXT_ << std::endl;
    return;
  }

  // The real frame size is authoritative: on Android it is only known
  // once the first bus frame arrives (init() seeded it from the config
  // desired_input_* values).
  m_image_width = frame.cols;
  m_image_height = frame.rows;

  // Not const: a feed that resumes at a new frame size updates them.
  int center_x = frame.cols / 2;
  int center_y = frame.rows / 2;
  // Define the length of the cross arms (you can adjust this)
  int cross_arm_length = 30; // pixels

  float scaled_width = w * m_image_width;
  float scaled_height = h * m_image_height;
  // Clamp coordinates within frame boundaries using std::clamp for conciseness
  // and safety Assuming radius is the side length, so bbox_x + radius should be
  // <= width
  float scaled_x =
      std::clamp(x * m_image_width, 0.0f, m_image_width - scaled_width);
  float scaled_y =
      std::clamp(y * m_image_height, 0.0f, m_image_height - scaled_height);

  // Template cap (CA-0045): the backend's working set grows with the seed
  // box pixels, so a near-full-frame box is the dominant RSS consumer. When
  // the seed box covers more than m_max_template_fraction of the frame
  // area, the tracker runs on a copy of the frame downscaled by
  // template_scale = sqrt(cap / area) - the seed box still covers the same
  // fraction of the tracker's input, but its pixel count is bounded to
  // cap x frame_area. Coordinates are mapped back on the way out, so the
  // wire stays in full-frame normalized 0..1. At template_scale == 1.0
  // (cap off or box under the threshold) the tracker gets `frame`
  // unchanged, same as before.
  float template_scale = 1.0f;
  const float seed_area_fraction = w * h;
  if (m_max_template_fraction > 0.0 &&
      seed_area_fraction > m_max_template_fraction) {
    // floor: degenerate caps still leave the tracker a usable input size
    template_scale = std::clamp<float>(
        std::sqrt(m_max_template_fraction / seed_area_fraction), 0.1f, 1.0f);
    std::cout << _INFO_CONSOLE_BOLD_TEXT << "template cap:" << _LOG_CONSOLE_TEXT
              << " seed box area " << seed_area_fraction << " > "
              << m_max_template_fraction << _INFO_CONSOLE_BOLD_TEXT
              << " -> track scale " << _LOG_CONSOLE_TEXT << template_scale
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
  }
  const float restore_scale = 1.0f / template_scale;

  cv::Rect2d bbox_2d(scaled_x * template_scale, scaled_y * template_scale,
                     scaled_width * template_scale, scaled_height * template_scale);
  cv::Rect bbox(bbox_2d);

  // Validate tracking rectangle based on dimensions and bounds, not position
  // x=0 is valid (left edge of frame), so check width/height instead
  m_is_tracking_active_initial = (w > 0.01f && h > 0.01f && 
                                  x >= 0.0f && y >= 0.0f && 
                                  (x + w) <= 1.0f && (y + h) <= 1.0f);
  if (m_is_tracking_active_initial) {
    // A fresh tracker per session: OpenCV trackers cannot be re-initialized
    // in place - e.g. KCF's update() throws cv::Exception after a second
    // init(). The previous session has been joined by now, so this thread is
    // the only user of m_tracker/m_legacy_tracker.
    createTracker();
    // Re-initialize tracker with the new bounding box on the first frame
    // (downscaled copy when the template cap is active)
    if (template_scale < 1.0f) {
      cv::resize(frame, track_frame, cv::Size(), template_scale, template_scale,
                 cv::INTER_AREA);
    }
    const cv::Mat &seed_frame = (template_scale < 1.0f) ? track_frame : frame;
    if (m_islegacy)
      m_legacy_tracker->init(seed_frame, bbox_2d);
    else
      m_tracker->init(seed_frame, bbox);

    // DE-0279: the held box in normalized coords - the reseed source
    // when the feed returns at a new frame size.
    m_last_bbox_norm =
        cv::Rect2d(scaled_x / m_image_width, scaled_y / m_image_height,
                   scaled_width / m_image_width, scaled_height / m_image_height);
    m_have_last_bbox = true;

    if (m_callback_tracker)
      m_callback_tracker->onTrackStatusChanged(
          TrackingTarget_STATUS_TRACKING_DETECTED);
  } else {
    if (m_callback_tracker)
      m_callback_tracker->onTrackStatusChanged(
          TrackingTarget_STATUS_TRACKING_STOPPED);
  }

  if (m_tracking_session != session)
    return;  // superseded during seeding
  m_process = true;
  m_reacquire_deadline = std::chrono::steady_clock::time_point();
  bool track_success = m_is_tracking_active_initial;
  uint64_t frame_counter = 0;

  bool current_valid_track_status =
      false; // Initialize to false, assuming no track initially
  bool unrouted_gap_open = false;
  unrouted_idle_logged = false;

  // --- Main Tracking and Streaming Loop ---
  while (m_process && m_tracking_session == session) {
    auto start_time = std::chrono::high_resolution_clock::now();

    if (!readFrame(frame) || frame.empty()) {
      if (frameSourceLastReadUnrouted()) {
        unrouted_gap_open = true;
        m_consecutive_read_failures = 0;
        if (!unrouted_idle_logged) {
          unrouted_idle_logged = true;
          std::cout << _INFO_CONSOLE_BOLD_TEXT
                    << "frame bus channel has no route - tracker idle"
                    << _NORMAL_CONSOLE_TEXT_ << std::endl;
        }
        wait_time_nsec(0, 200000000);
        continue;
      }
      unrouted_idle_logged = false;
      if (m_consecutive_read_failures == 0) {
        m_feed_gap_since = std::chrono::steady_clock::now();
      }
      m_consecutive_read_failures++;

      if (m_consecutive_read_failures >= MAX_READ_FAILURES) {
        if (m_tracking_session != session)
          break;  // superseded session: exit the thread, not the process
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "FATAL:" << _INFO_CONSOLE_TEXT
                  << " Too many consecutive video read failures ("
                  << m_consecutive_read_failures << ")."
#ifdef DE_ANDROID
                  << " Ending the tracking session."
#else
                  << " Exiting application."
#endif
                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
        if (m_callback_tracker)
          m_callback_tracker->onTrackStatusChanged(
              TrackingTarget_STATUS_TRACKING_STOPPED);
#ifdef DE_ANDROID
        // AN-0204: a dead producer must not kill the module host
        // process - the session ends instead of exit()ing.
        break;
#else
        exit(EXIT_FAILURE);
#endif
      }
      
      // DE-0279: while a track is held, a feed gap inside FEED_GAP_HOLD_MS
      // is a transition, not a dead camera - the phone's camera split/merge
      // on an FPV open/close starves the frame bus for ~1 s. No STOPPED
      // lands here; the lock resumes when the first good frame arrives.
      // Past the window the camera counts as gone and the old per-failure
      // STOPPED path applies, so a real empty sequence still stops.
      const int64_t feed_gap_ms =
          std::chrono::duration_cast<std::chrono::milliseconds>(
              std::chrono::steady_clock::now() - m_feed_gap_since)
              .count();
      if (m_is_tracking_active_initial && feed_gap_ms < FEED_GAP_HOLD_MS) {
        if (m_consecutive_read_failures == 1) {
          std::cerr << _ERROR_CONSOLE_BOLD_TEXT_
                    << "WARNING:" << _INFO_CONSOLE_TEXT
                    << " Video feed gap - holding the lock for up to "
                    << FEED_GAP_HOLD_MS << " ms." << _NORMAL_CONSOLE_TEXT_
                    << std::endl;
        }
        wait_time_nsec(0, 200000000);   // 200 ms failure backoff
        continue;
      }

      std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "WARNING:" << _INFO_CONSOLE_TEXT
                << " Captured an empty frame. Stopping tracking. (Failure "
                << m_consecutive_read_failures << "/" << MAX_READ_FAILURES << ")"
                << _NORMAL_CONSOLE_TEXT_ << std::endl;
      if (m_tracking_session != session)
        break;  // superseded session: do not clear the new session's lock state
      if (m_callback_tracker)
        m_callback_tracker->onTrackStatusChanged(
            TrackingTarget_STATUS_TRACKING_STOPPED);

      wait_time_nsec(0, 200000000);   // 200 ms failure backoff

      continue;
    }

    // CA-0059: a route change on the channel socket means this frame is
    // a DIFFERENT camera, not the old feed resumed - the held box is a
    // position on the old image. Drop the lock and report lost instead
    // of letting the DE-0279 resize path reseed it onto the new camera.
    if (frameSourceRouteChanged()) {
      std::cout << _INFO_CONSOLE_BOLD_TEXT
                << "frame bus route changed to a new camera ("
                << _LOG_CONSOLE_TEXT << frame.cols << "x" << frame.rows
                << _INFO_CONSOLE_BOLD_TEXT
                << ") - lock dropped, reporting lost"
                << _NORMAL_CONSOLE_TEXT_ << std::endl;
      m_have_last_bbox = false;
      m_reacquire_deadline = std::chrono::steady_clock::time_point();
      m_is_tracking_active_initial = false;
      track_success = false;
      m_valid_track = false;
      if (current_valid_track_status) {
        current_valid_track_status = false;
        if (m_callback_tracker)
          m_callback_tracker->onTrackStatusChanged(
              TrackingTarget_STATUS_TRACKING_LOST);
      }
      // geometry follows the new feed
      m_image_width = frame.cols;
      m_image_height = frame.rows;
      center_x = frame.cols / 2;
      center_y = frame.rows / 2;
      m_consecutive_read_failures = 0;
    }

    // Feed gap ended: the lock held through it. Arm the re-acquire window
    // and, when the capture chain came back at a new frame size (a
    // different producer now feeds the bus), reseed the tracker on this
    // frame at the held box mapped into the new pixels (DE-0279).
    if (m_consecutive_read_failures > 0 || unrouted_gap_open) {
      m_consecutive_read_failures = 0;
      unrouted_gap_open = false;
      unrouted_idle_logged = false;
      if (m_is_tracking_active_initial && track_success) {
        m_reacquire_deadline =
            std::chrono::steady_clock::now() +
            std::chrono::milliseconds(REACQUIRE_HOLD_MS);
        if ((frame.cols != m_image_width || frame.rows != m_image_height) &&
            m_have_last_bbox) {
          std::cout << _INFO_CONSOLE_BOLD_TEXT
                    << "feed resumed at a new frame size: " << _LOG_CONSOLE_TEXT
                    << m_image_width << "x" << m_image_height << " -> "
                    << frame.cols << "x" << frame.rows
                    << _INFO_CONSOLE_BOLD_TEXT << " - reseeding the held lock"
                    << _NORMAL_CONSOLE_TEXT_ << std::endl;
          m_image_width = frame.cols;
          m_image_height = frame.rows;
          center_x = frame.cols / 2;
          center_y = frame.rows / 2;
          const float re_w =
              static_cast<float>(m_last_bbox_norm.width * frame.cols);
          const float re_h =
              static_cast<float>(m_last_bbox_norm.height * frame.rows);
          const float re_x = std::clamp<float>(
              static_cast<float>(m_last_bbox_norm.x * frame.cols), 0.0f,
              frame.cols - re_w);
          const float re_y = std::clamp<float>(
              static_cast<float>(m_last_bbox_norm.y * frame.rows), 0.0f,
              frame.rows - re_h);
          bbox_2d = cv::Rect2d(re_x * template_scale, re_y * template_scale,
                               re_w * template_scale, re_h * template_scale);
          bbox = cv::Rect(bbox_2d);
          if (template_scale < 1.0f) {
            cv::resize(frame, track_frame, cv::Size(), template_scale,
                       template_scale, cv::INTER_AREA);
          }
          const cv::Mat &reseed_frame =
              (template_scale < 1.0f) ? track_frame : frame;
          createTracker();
          if (m_islegacy)
            m_legacy_tracker->init(reseed_frame, bbox_2d);
          else
            m_tracker->init(reseed_frame, bbox);
        }
      }
    }

    // --- Tracking Logic ---
    if (m_is_tracking_active_initial) // Use the initial tracking state
    {
      const bool should_skip_track_process =
          (frame_counter % m_frame_to_skip_between_track_process) != 0;

      // Update tracking status only when processed ---
      if (!should_skip_track_process) {

        if (template_scale < 1.0f) {
          cv::resize(frame, track_frame, cv::Size(), template_scale,
                     template_scale, cv::INTER_AREA);
        }
        const cv::Mat &update_frame =
            (template_scale < 1.0f) ? track_frame : frame;
        bool update_ok = m_islegacy
            ? m_legacy_tracker->update(update_frame, bbox_2d)
            : m_tracker->update(update_frame, bbox);
        if (update_ok) {
          // Real success: disarm the post-gap window and remember the box
          // (normalized - a resumed feed may return at a new frame size).
          m_reacquire_deadline = std::chrono::steady_clock::time_point();
          const cv::Rect2d tracked_box =
              m_islegacy ? bbox_2d : cv::Rect2d(bbox);
          m_last_bbox_norm = cv::Rect2d(
              revScaleX(tracked_box.x * restore_scale),
              revScaleY(tracked_box.y * restore_scale),
              revScaleX(tracked_box.width * restore_scale),
              revScaleY(tracked_box.height * restore_scale));
          m_have_last_bbox = true;
        } else if (m_have_last_bbox &&
                   std::chrono::steady_clock::now() < m_reacquire_deadline) {
          // DE-0279: inside the post-gap re-acquire window a failed update
          // holds the last box and reports nothing - the split/merge
          // transition can throw the template off for a few frames.
          bbox_2d = cv::Rect2d(
              m_last_bbox_norm.x * m_image_width * template_scale,
              m_last_bbox_norm.y * m_image_height * template_scale,
              m_last_bbox_norm.width * m_image_width * template_scale,
              m_last_bbox_norm.height * m_image_height * template_scale);
          bbox = cv::Rect(bbox_2d);
          update_ok = true;
        }
        track_success = update_ok;
        m_valid_track = track_success;

        // Report status change immediately after an update attempt
        if (m_callback_tracker) {
          if (track_success != current_valid_track_status) {
            current_valid_track_status = track_success;
            m_callback_tracker->onTrackStatusChanged(
                track_success ? TrackingTarget_STATUS_TRACKING_DETECTED
                              : TrackingTarget_STATUS_TRACKING_LOST);
          }
        }
      }

      if (track_success) {
        // tracking recovered - take the failure note off the overlay
        if (m_overlay_failure_drawn && m_callback_tracker) {
          m_callback_tracker->onCameraOverlayRemoveText();
          m_overlay_failure_drawn = false;
        }

        // Draw bounding box on every frame regardless of update skip
        if (m_de_camera_draw) {
          // bbox only changes when the tracker update runs, so the camera
          // overlay rect is sent on the same cadence instead of drawing
          // locally on the frame.
          if (!should_skip_track_process && m_callback_tracker) {
            if (m_islegacy) {
              m_callback_tracker->onCameraOverlayRect(
                  revScaleX(bbox_2d.x * restore_scale),
                  revScaleY(bbox_2d.y * restore_scale),
                  revScaleX(bbox_2d.width * restore_scale),
                  revScaleY(bbox_2d.height * restore_scale));
            } else {
              m_callback_tracker->onCameraOverlayRect(
                  revScaleX(bbox.x * restore_scale),
                  revScaleY(bbox.y * restore_scale),
                  revScaleX(bbox.width * restore_scale),
                  revScaleY(bbox.height * restore_scale));
            }
            m_overlay_shape_drawn = true;
          }
        } else if (m_islegacy)
          cv::rectangle(
              frame,
              cv::Rect2d(bbox_2d.x * restore_scale, bbox_2d.y * restore_scale,
                         bbox_2d.width * restore_scale,
                         bbox_2d.height * restore_scale),
              cv::Scalar(0, 0, 200), 2, 1);
        else
          cv::rectangle(
              frame,
              cv::Rect(bbox.x * restore_scale, bbox.y * restore_scale,
                       bbox.width * restore_scale, bbox.height * restore_scale),
              cv::Scalar(0, 0, 200), 2, 1);

        const bool should_skip_message =
            (frame_counter % m_frames_to_skip_between_messages) != 0;
        if (!should_skip_track_process && m_callback_tracker) {
          if (m_islegacy) {
            m_callback_tracker->onTrack(
                revScaleX(bbox_2d.x * restore_scale),
                revScaleY(bbox_2d.y * restore_scale),
                revScaleX(bbox_2d.width * restore_scale),
                revScaleY(bbox_2d.height * restore_scale),
                should_skip_message);
          } else {
            m_callback_tracker->onTrack(
                revScaleX(bbox.x * restore_scale),
                revScaleY(bbox.y * restore_scale),
                revScaleX(bbox.width * restore_scale),
                revScaleY(bbox.height * restore_scale),
                should_skip_message);
          }
        }
      } else {
        if (m_de_camera_draw) {
          // drop the tracking rect only - the crosshair stays. Show the
          // failure note through de_camera's overlay instead of painting it
          // on the frame.
          if (m_overlay_shape_drawn && m_callback_tracker) {
            m_callback_tracker->onCameraOverlayRemoveRect();
            m_overlay_shape_drawn = false;
          }
          if (m_callback_tracker) {
            m_callback_tracker->onCameraOverlayText(
                revScaleX(100), revScaleY(80), revScaleY(25),
                "Tracking failure detected");
            m_overlay_failure_drawn = true;
          }
        } else {
          cv::putText(frame, "Tracking failure detected", cv::Point(100, 80),
                      cv::FONT_HERSHEY_SIMPLEX, 0.75, cv::Scalar(0, 0, 255), 2);
        }
        m_valid_track = false;
      }
      // Draw crosshair if tracking was started and crosshair is enabled
      if (m_crosshair) {
        if (m_de_camera_draw) {
          // static '+' at frame center - sent as de_camera overlay shapes
          // instead of painting them on the frame. The facade re-sends the
          // SET_SHAPE periodically so the shape survives a de_camera restart.
          if (m_callback_tracker) {
            m_callback_tracker->onCameraOverlayCrosshair(
                revScaleX(center_x), revScaleY(center_y),
                revScaleY(cross_arm_length));
            m_overlay_crosshair_drawn = true;
          }
        } else {
          cv::line(frame, cv::Point(center_x - cross_arm_length, center_y),
                   cv::Point(center_x + cross_arm_length, center_y),
                   cv::Scalar(0, 255, 0), 2);
          cv::line(frame, cv::Point(center_x, center_y - cross_arm_length),
                   cv::Point(center_x, center_y + cross_arm_length),
                   cv::Scalar(0, 255, 0), 2);
        }
      }
    }

    if (m_virtual_device_opened) {
      cv::cvtColor(frame, yuv_frame, cv::COLOR_BGR2YUV_I420);
      // Check continuity once after conversion. Size check is critical.
      if (yuv_frame.isContinuous() &&
          yuv_frame.total() * yuv_frame.elemSize() == m_yuv_frame_size) {
        ssize_t bytes_written =
            write(m_video_fd, yuv_frame.data, m_yuv_frame_size);
        if (bytes_written < 0) {
          std::cout << "Error: Failed to write frame to " << m_output_video_path
                    << ": " << strerror(errno) << " (errno: " << errno << ")"
                    << std::endl;

          if (errno == EAGAIN || errno == EWOULDBLOCK) {
            // This warning is fine to output, but don't stop the loop.
            // Consider adding a counter for repeated warnings to avoid spamming
            // console.
            std::cerr << "Warning: Virtual device " << m_output_video_path
                      << " buffer full? Try reading from it." << std::endl;
            // No `continue` here, we still want to process the frame and
            // display if needed. The next write might succeed if the reader
            // catches up.
          }
          // For other severe errors, consider setting m_process = false;
        }
      } else {
        // This indicates a critical error in setup or understanding of
        // m_yuv_frame_size/conversion.
        std::cerr << "Fatal Error: YUV frame is not continuous or has "
                     "unexpected size ("
                  << yuv_frame.total() * yuv_frame.elemSize() << " vs "
                  << m_yuv_frame_size
                  << "). Cannot write to V4L2 device. Stopping stream."
                  << std::endl;
        // Consider setting m_process = false; or closing m_video_fd
      }
    }

    auto end_time = std::chrono::high_resolution_clock::now();
    auto elapsed_time = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time - start_time);

    if (elapsed_time < target_frame_time_ms) {
      auto sleep_for = (target_frame_time_ms - elapsed_time);
      wait_time_nsec(0, sleep_for.count() * 1000000L);
#ifdef DDEBUG
      std::cout << "Elapsed: " << elapsed_time.count()
                << "ms, Sleeping for: " << sleep_for.count() << "ms"
                << std::endl;
#endif
    }
#ifdef DDEBUG
    else {
      std::cout << _INFO_CONSOLE_BOLD_TEXT << "Warning: Frame processing took "
                << _LOG_CONSOLE_BOLD_TEXT << elapsed_time.count() << "ms "
                << _INFO_CONSOLE_BOLD_TEXT << ", exceeding target "
                << _LOG_CONSOLE_BOLD_TEXT << target_frame_time_ms.count()
                << "ms." << _INFO_CONSOLE_BOLD_TEXT
                << " Cannot maintain 30 FPS." << _NORMAL_CONSOLE_TEXT_
                << std::endl;
    }
#endif

#ifdef DDEBUG
    if (frame_counter % 10 == 0) {
      std::cout << _INFO_CONSOLE_BOLD_TEXT
                << "Elapsed: " << _LOG_CONSOLE_BOLD_TEXT << elapsed_time.count()
                << "ms" << std::endl;
    }
#endif

    ++frame_counter;
  } // End of while (m_process) loop

  // A superseded thread exits the loop without touching session flags: the
  // new session owns m_is_ai_driven_reinit now and tracking is still on.
  if (m_tracking_session == session) {
    // Only print "tracking off" for non-AI-driven reinitializations
    if (!m_is_ai_driven_reinit) {
      std::cout << _LOG_CONSOLE_BOLD_TEXT << "tracking off" << _NORMAL_CONSOLE_TEXT_
                << std::endl;
    }

    // Reset AI-driven flag
    m_is_ai_driven_reinit = false;
  }
}