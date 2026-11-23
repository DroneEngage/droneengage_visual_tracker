#ifndef TRACKER_SIM_HPP_
#define TRACKER_SIM_HPP_

/**
 * @file tracker_sim.hpp
 * @brief GL-0224: the de_tracker_sim-only frame pipeline. Compiles into
 *        the sim target only (CMakeLists filters it out of the shared
 *        glob); the production binary carries no symbol from this file.
 *
 * CSimFrameSource is the sim CFrameSource: open() needs no /dev/video
 * node - frames are drawn locally, one frame per "track_targets" feed
 * message (schema: {t_ms, targets: [{trk, cls, box: [x,y,w,h]}]}, the
 * box top-left and normalized 0..1). A seeded noise background plus one
 * seeded noise rectangle per target give the pixel tracker real
 * features to hold; a target's texture comes from
 * rng(seed, "tracker", "target", trk), so the same trk keeps the same
 * texture between frames. Images are never streamed over the feed.
 *
 * read() blocks until a frame is queued and fails after 2 s of feed
 * silence, so the caller's MAX_READ_FAILURES path stays under test.
 *
 * CTrackerSim is the CSensorDriverBase wiring (the GL-0207 pattern):
 * the base owns the isSim() gate, the truth writer and the feed bind on
 * sim.feed.port; what stays here is the "track_targets" kind ->
 * CSimFrameSource::pushTargets wiring.
 */

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <map>
#include <mutex>
#include <string>

#include "../de_common/de_sim/de_sensor_driver_base.hpp"
#include "../de_common/helpers/json_nlohmann.hpp"
#include "frame_source.hpp"

namespace de {
namespace tracker {

class CSimFrameSource : public CFrameSource
{
public:
    CSimFrameSource() = default;
    ~CSimFrameSource() override;

    /**
     * @brief No device to open: remembers the frame size (the desired
     *        size or 640x480), seeds the background texture and
     *        registers as the active source for feed pushes.
     */
    bool open(const std::string& source_path,
              int desired_width, int desired_height) override;

    /**
     * @brief Pop the oldest queued frame. Blocks up to
     *        READ_TIMEOUT_MS for a feed message; false when the feed
     *        stayed silent or the source closed.
     */
    bool read(cv::Mat& frame) override;

    bool isOpen() const override { return m_opened.load(); }
    void close() override;
    int frameWidth() const override { return m_width; }
    int frameHeight() const override { return m_height; }

    /**
     * @brief Draw one frame for a track_targets message and queue it.
     *        Runs on the feed receive thread: a background copy plus a
     *        small patch paste per target.
     */
    void onTrackTargets(const Json_de& data);

    /// The feed callback lands here; a no-op before open() or after
    /// close() of the active source.
    static void pushTargets(const Json_de& data);

private:
    /// seeded full-frame noise, dark half of the byte range
    cv::Mat makeBackground() const;

    /// seeded per-trk texture (bright half), generated once per trk
    const cv::Mat& targetTexture(const std::string& trk);

    /// background copy + one textured rectangle per target
    cv::Mat drawFrame(const Json_de& data);

    /// feed silence that fails a read
    static constexpr int READ_TIMEOUT_MS = 2000;

    /// draw backlog cap; the oldest frames drop when reads lag
    static constexpr size_t MAX_QUEUED_FRAMES = 8;

    /// the open source, or nullptr - guarded by activeMutex()
    static CSimFrameSource* s_active;
    static std::mutex& activeMutex();

    std::atomic<bool> m_opened {false};
    int m_width = 640;
    int m_height = 480;
    cv::Mat m_background;

    std::map<std::string, cv::Mat> m_target_textures;

    std::mutex m_mutex;
    std::condition_variable m_cv;
    std::deque<cv::Mat> m_frames;
};


class CTrackerSim : private de::sim::CSensorDriverBase
{
public:
    static CTrackerSim& getInstance()
    {
        static CTrackerSim instance;
        return instance;
    }

    CTrackerSim(CTrackerSim const&)          = delete;
    void operator=(CTrackerSim const&)       = delete;

    /// base init (isSim gate, truth writer, feed bind), then subscribe
    /// "track_targets"
    void init();

    /// feed + truth writer teardown
    void uninit();

private:
    /// the tag the base prints before a feed-bind failure
    CTrackerSim() : de::sim::CSensorDriverBase("de_tracker_sim") {}
    ~CTrackerSim() { uninit(); }

    /// one drawn frame per message, into the active frame source
    void onTrackTargets(const de::sim::FeedMessage& msg);
};

} // namespace tracker
} // namespace de

#endif
