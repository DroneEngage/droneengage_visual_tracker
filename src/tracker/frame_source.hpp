#ifndef FRAME_SOURCE_HPP_
#define FRAME_SOURCE_HPP_

/**
 * @file frame_source.hpp
 * @brief GL-0224: the frame-source seam between CTracker and the
 *        hardware boundary.
 *
 * CTracker used to own a cv::VideoCapture directly. The capture is now
 * behind CFrameSource so each build flavour picks its own source:
 *   - production Linux: CFrameSourceV4L2 (frame_source_v4l2.cpp) -
 *     the same VideoCapture code as before, no behaviour change;
 *   - Android (AN-0204): CFrameBusCapture in video.hpp, wired through
 *     the DE_ANDROID branches, not through this interface;
 *   - de_tracker_sim: CSimFrameSource in tracker_sim.hpp - frames are
 *     drawn from "track_targets" feed messages, no device to open.
 *
 * One fresh BGR frame per read(); a false return means an empty or
 * failed read. Channel sources distinguish an unrouted channel through
 * lastReadUnrouted() so the caller does not count it as producer failure.
 */

#include <string>

#include <opencv2/opencv.hpp>

namespace de {
namespace tracker {

class CFrameSource
{
public:
    virtual ~CFrameSource() = default;

    /**
     * @brief Open the source.
     * @param source_path the capture spec the module config produced -
     *        a /dev/videoN path on Linux; the sim source ignores it.
     * @param desired_width requested frame width, <= 0 for "no
     *        preference" (the source then reports its own size)
     * @param desired_height requested frame height, same rule
     * @return true when the source is ready for read()
     */
    virtual bool open(const std::string& source_path,
                      int desired_width, int desired_height) = 0;

    /** @brief One fresh BGR frame; false = empty or failed read. */
    virtual bool read(cv::Mat& frame) = 0;

    /// true while the source is open
    virtual bool isOpen() const = 0;

    /// release the source; safe when never opened
    virtual void close() = 0;

    /// the negotiated frame size (valid after a successful open)
    virtual int frameWidth() const = 0;
    virtual int frameHeight() const = 0;

    /**
     * @brief true once after the source started serving a different
     *        camera - on a de_capture channel a route change. The
     *        tracker drops its lock then (CA-0059); sources that cannot
     *        change camera (V4L2, sim, the Android producer bus)
     *        keep the default.
     */
    virtual bool consumeRouteChanged() { return false; }

    virtual bool lastReadUnrouted() const { return false; }

    /**
     * @brief cam_id of the camera this source serves now (CA-0089), ""
     *        when the source cannot name one. The de_capture channel
     *        source reports the reply's cam_id; V4L2 and sim keep ""
     *        and the configured cam_id covers them.
     */
    virtual std::string currentCamId() const { return ""; }
};

/**
 * @brief The production source: the cv::VideoCapture V4L2 code that
 *        used to live inline in CTracker::init - same open sequence,
 *        same property sets, same console output.
 */
#ifndef DE_ANDROID
class CFrameSourceV4L2 : public CFrameSource
{
public:
    bool open(const std::string& source_path,
              int desired_width, int desired_height) override;
    bool read(cv::Mat& frame) override;
    bool isOpen() const override;
    void close() override;
    int frameWidth() const override { return m_width; }
    int frameHeight() const override { return m_height; }

private:
    cv::VideoCapture video_capture;
    int m_width = 0;
    int m_height = 0;
};
#endif

} // namespace tracker
} // namespace de

#endif
