#include "frame_source.hpp"

#include <cstdlib>
#include <iostream>

#include "../de_common/helpers/colors.hpp"

using namespace de::tracker;


bool CFrameSourceV4L2::open(const std::string& source_path,
                            int desired_width, int desired_height)
{
  // Bound each frame read so a stalled producer cannot pin the capture
  // thread past its stop flag. The V4L2 backend opens the device
  // O_NONBLOCK and waits in select() for up to
  // OPENCV_VIDEOIO_V4L_SELECT_TIMEOUT seconds (default 10) per read. With
  // a 1 s bound a stalled read() returns an empty frame and the loop
  // re-checks m_process/m_tracking_session. The variable is read once by
  // OpenCV on the first frame ioctl, so it must be set before open();
  // overwrite=0 keeps an operator-set value.
  setenv("OPENCV_VIDEOIO_V4L_SELECT_TIMEOUT", "1", 0);

  video_capture.open(source_path.c_str(), cv::CAP_V4L2);
  if (!video_capture.isOpened()) {
    // TODO: send error message to WebClient please.

    std::cout << _ERROR_CONSOLE_BOLD_TEXT_
              << "FATAL ERROR:" << _BK_RED_WHITE_TEXT_
              << " could not open camera at " << _ERROR_CONSOLE_TEXT_
              << source_path << _NORMAL_CONSOLE_TEXT_ << std::endl;

    return false;
  }

  // Set camera properties once after opening.
  // Apply desired resolution if provided (>0), then FPS and FOURCC.
  if (desired_width > 0 && desired_height > 0) {
    video_capture.set(cv::CAP_PROP_FRAME_WIDTH, desired_width);
    video_capture.set(cv::CAP_PROP_FRAME_HEIGHT, desired_height);
  }
  video_capture.set(cv::CAP_PROP_FPS, 30);
  video_capture.set(cv::CAP_PROP_FOURCC,
                    cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));

  m_width = static_cast<int>(video_capture.get(cv::CAP_PROP_FRAME_WIDTH));
  m_height = static_cast<int>(video_capture.get(cv::CAP_PROP_FRAME_HEIGHT));

  if (m_width == 0 || m_height == 0) {
    std::cerr << _ERROR_CONSOLE_BOLD_TEXT_
              << "Error: Failed to get camera resolution from " << source_path
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    video_capture.release();
    return false;
  }

  std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_
            << "-------------------------------------------"
            << _NORMAL_CONSOLE_TEXT_ << std::endl;

  std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_
            << "Video Capture:" << _LOG_CONSOLE_BOLD_TEXT << source_path
            << _NORMAL_CONSOLE_TEXT_ << std::endl;

  // Ensure FOURCC is set (some drivers require set after open and before reads)
  video_capture.set(cv::CAP_PROP_FOURCC,
                    cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));

  return true;
}


bool CFrameSourceV4L2::read(cv::Mat& frame)
{
  return video_capture.read(frame) && !frame.empty();
}


bool CFrameSourceV4L2::isOpen() const
{
  return video_capture.isOpened();
}


void CFrameSourceV4L2::close()
{
  if (video_capture.isOpened()) {
    video_capture.release();
  }
}
