#include <stdio.h>
#include <string.h>
#include <iostream>
#include <fstream>       
#include <iostream>      // For input/output operations (e.g., std::cout, std::cerr)
#include <filesystem>    // For directory iteration and path manipulation (C++17+)
#include <algorithm>     // For std::remove_if (used for trimming whitespace)
#include <stdexcept>     // For std::runtime_error
#include <vector>
 #include <fcntl.h>
 #include <unistd.h>
 #include <sys/ioctl.h>
 #include <linux/videodev2.h>
 #include <errno.h>


#include "../de_common/helpers/colors.hpp"

#include "video.hpp"

using namespace de::tracker;

namespace fs = std::filesystem; // Use a shorter alias for std::filesystem



/**
 * @brief Queries the current resolution of a V4L2 video device.
 *
 * This function attempts to open the specified video device and use the
 * VIDIOC_G_FMT ioctl to retrieve its current width and height.
 *
 * @param video_device_path The path to the V4L2 video device (e.g., "/dev/video0").
 * @param width Reference to an unsigned int to store the retrieved width.
 * @param height Reference to an unsigned int to store the retrieved height.
 * @return true if the resolution was successfully retrieved, false otherwise.
 */
bool CVideo::getVideoResolution (const std::string& video_device_path, unsigned int& width, unsigned int& height)
{
    // Initialize output parameters
    width = 0;
    height = 0;

    // Check if the path looks like a V4L2 device
    if (video_device_path.rfind("/dev/video", 0) != 0) {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Error: " << _ERROR_CONSOLE_BOLD_TEXT_ << video_device_path << _NORMAL_CONSOLE_TEXT_ << " does not appear to be a V4L2 device path (does not start with /dev/video)." << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    int fd = open(video_device_path.c_str(), O_RDONLY | O_NONBLOCK);
    if (fd < 0) {
        std::cout << _ERROR_CONSOLE_TEXT_ << "Error: Failed to open V4L2 device " << _ERROR_CONSOLE_BOLD_TEXT_ << video_device_path << _NORMAL_CONSOLE_TEXT_ <<  ": " << strerror(errno) << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    struct v4l2_format fmt = {0};
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE; // We are querying a capture device

    if (CVideo::xioctl(fd, VIDIOC_G_FMT, &fmt) == 0) {
        width = fmt.fmt.pix.width;
        height = fmt.fmt.pix.height;
        std::cout << _SUCCESS_CONSOLE_TEXT_ << "Queried V4L2 device " << _LOG_CONSOLE_BOLD_TEXT << video_device_path
                  << _SUCCESS_CONSOLE_TEXT_ << " Resolution: " << _LOG_CONSOLE_BOLD_TEXT << width 
                  << _INFO_CONSOLE_TEXT << "x" << _LOG_CONSOLE_BOLD_TEXT << height << _NORMAL_CONSOLE_TEXT_ << std::endl;
        close(fd);
        return true;
    } else {
        std::cout << _ERROR_CONSOLE_TEXT_ << "Error: Failed to get format for V4L2 device " << video_device_path << ": " << strerror(errno) << _NORMAL_CONSOLE_TEXT_ << std::endl;
        close(fd);
        return false;
    }   
}

bool CVideo::getMaxSupportedResolution(const std::string& video_device_path, unsigned int& max_width, unsigned int& max_height)
{
    max_width = 0;
    max_height = 0;

    if (video_device_path.rfind("/dev/video", 0) != 0) {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "Error: " << _ERROR_CONSOLE_BOLD_TEXT_ << video_device_path << _NORMAL_CONSOLE_TEXT_ << " is not a V4L2 device path." << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    int fd = open(video_device_path.c_str(), O_RDONLY | O_NONBLOCK);
    if (fd < 0) {
        std::cout << _ERROR_CONSOLE_TEXT_ << "Error: Failed to open V4L2 device " << _ERROR_CONSOLE_BOLD_TEXT_ << video_device_path << _NORMAL_CONSOLE_TEXT_ <<  ": " << strerror(errno) << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    struct v4l2_fmtdesc fmtdesc = {};
    fmtdesc.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    for (fmtdesc.index = 0; xioctl(fd, VIDIOC_ENUM_FMT, &fmtdesc) == 0; ++fmtdesc.index)
    {
        struct v4l2_frmsizeenum frmsize = {};
        frmsize.pixel_format = fmtdesc.pixelformat;
        for (frmsize.index = 0; xioctl(fd, VIDIOC_ENUM_FRAMESIZES, &frmsize) == 0; ++frmsize.index)
        {
            if (frmsize.type == V4L2_FRMSIZE_TYPE_DISCRETE)
            {
                max_width = std::max(max_width, frmsize.discrete.width);
                max_height = std::max(max_height, frmsize.discrete.height);
            }
            else if (frmsize.type == V4L2_FRMSIZE_TYPE_STEPWISE || frmsize.type == V4L2_FRMSIZE_TYPE_CONTINUOUS)
            {
                max_width = std::max(max_width, frmsize.stepwise.max_width);
                max_height = std::max(max_height, frmsize.stepwise.max_height);
            }
        }
    }

    close(fd);

    if (max_width == 0 || max_height == 0)
    {
        std::cout << _ERROR_CONSOLE_TEXT_ << "Warning: Could not enumerate max resolution for " << video_device_path << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return false;
    }

    std::cout << _SUCCESS_CONSOLE_TEXT_ << "Max supported resolution for " << _LOG_CONSOLE_BOLD_TEXT << video_device_path
              << _SUCCESS_CONSOLE_TEXT_ << ": " << _LOG_CONSOLE_BOLD_TEXT << max_width << _INFO_CONSOLE_TEXT << "x" << _LOG_CONSOLE_BOLD_TEXT << max_height
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    return true;
}



// Function to trim leading and trailing whitespace from a string
std::string CVideo::trim(const std::string& str) {
    size_t first = str.find_first_not_of(" \t\n\r\f\v");
    if (std::string::npos == first) {
        return str; // No non-whitespace characters
    }
    size_t last = str.find_last_not_of(" \t\n\r\f\v");
    return str.substr(first, (last - first + 1));
}

/**
 * @brief Finds the index of a video device given its name.
 *
 * This function iterates through /sys/devices/virtual/video4linux/ directories,
 * reads the 'name' or 'card' file within each, and compares it to the
 * provided target device name.
 *
 * In the Video4Linux API, when multiple nodes exist for a single camera, the primary capture device is almost always the one with the lowest device index (e.g., video0). The higher-numbered node (e.g., video6) is often for metadata or a secondary, non-video-capture function
 *
 * @param targetDeviceName The name of the video device to search for.
 * @return The integer index of the device (e.g., 0 for /dev/video0),
 * or -1 if the device is not found.
 */
int CVideo::findVideoDeviceIndex(const std::string& targetDeviceName) {
    std::cout << _LOG_CONSOLE_BOLD_TEXT << ".... Searching for video device: " << _INFO_CONSOLE_BOLD_TEXT << targetDeviceName << _NORMAL_CONSOLE_TEXT_ << std::endl;

    const std::string prefix = "video";
    std::vector<int> matchingDeviceNumbers;

    try {
        for (const auto& entry : fs::directory_iterator("/dev")) {
            const std::string filename = entry.path().filename().string();

            // Match /dev/videoX pattern
            if (filename.rfind(prefix, 0) == 0 && filename.size() > prefix.size()) {
                // ... (Device number extraction remains the same)
                std::string numStr = filename.substr(prefix.size());
                if (std::all_of(numStr.begin(), numStr.end(), [](unsigned char c){ return std::isdigit(c); })) {
                    int deviceNumber = std::stoi(numStr);
                    fs::path deviceDir = "/sys/class/video4linux/" + filename;

                    if (!fs::exists(deviceDir)) continue;

                    std::string currentCardLabel;
                    // ... (Logic to read 'name' or 'card' remains the same)
                    fs::path nameFilePath = deviceDir / "name";
                    std::ifstream nameFile(nameFilePath);
                    if (nameFile.is_open()) {
                        std::getline(nameFile, currentCardLabel);
                        nameFile.close();
                    } else {
                        fs::path cardFilePath = deviceDir / "card";
                        std::ifstream cardFile(cardFilePath);
                        if (cardFile.is_open()) {
                            std::getline(cardFile, currentCardLabel);
                            cardFile.close();
                        }
                    }
                    
                    if (trim(currentCardLabel) == trim(targetDeviceName)) {
                        matchingDeviceNumbers.push_back(deviceNumber);
                    }
                }
            }
        }
    } catch (const fs::filesystem_error& e) {
        std::cerr << _ERROR_CONSOLE_BOLD_TEXT_ << "Filesystem error: " << e.what() << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return -1;
    }

    // After iterating through all devices, select the lowest index
    if (!matchingDeviceNumbers.empty()) {
        int lowestIndex = *std::min_element(matchingDeviceNumbers.begin(), matchingDeviceNumbers.end());
        std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << ".... Found primary device: " << _INFO_CONSOLE_BOLD_TEXT << "/dev/video" << lowestIndex << _NORMAL_CONSOLE_TEXT_ << std::endl;
        return lowestIndex;
    }

    std::cout << "Device '" << targetDeviceName << "' not found." << std::endl;
    return -1;
}


#ifdef DE_ANDROID

#include <sys/socket.h>
#include <sys/un.h>
#include <opencv2/imgproc.hpp>

#include "../de_common/helpers/helpers.hpp"

/**
 * How long read() waits for a fresh slot before reporting a failure.
 * The capture loop's MAX_READ_FAILURES counter then trips on a producer
 * that is dead for ~25 s, while a bus that simply starts after the
 * module never reaches it.
 */
static constexpr uint64_t FRAME_BUS_READ_TIMEOUT_US = 500000;

bool CFrameBusCapture::open (const std::string& socket_path)
{
    m_socket_path = socket_path;
    m_last_seq = 0;
    m_size_logged = false;

    if (socket_path.empty())
    {
        return false;
    }

    if (!m_client.connect(socket_path))
    {
        return false;
    }

    // The tracker wants the stock camera behaviour; ask on every
    // (re)connect so a restarted producer gets it too.
    sendControlLine("profile=default");
    return true;
}

void CFrameBusCapture::close ()
{
    m_client.close();
}

bool CFrameBusCapture::isOpen () const
{
    return m_client.connected();
}

bool CFrameBusCapture::sendControlLine (const std::string& line)
{
    if (m_socket_path.empty())
    {
        return false;
    }

    const int fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
    if (fd < 0)
    {
        return false;
    }

    struct sockaddr_un addr {};
    addr.sun_family = AF_UNIX;
    if (m_socket_path.size() >= sizeof(addr.sun_path))
    {
        ::close(fd);
        return false;
    }
    std::strncpy(addr.sun_path, m_socket_path.c_str(), sizeof(addr.sun_path) - 1);

    bool ok = false;
    if (::connect(fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) == 0)
    {
        const std::string wire = line + "\n";
        ok = (::send(fd, wire.c_str(), wire.size(), MSG_NOSIGNAL)
              == static_cast<ssize_t>(wire.size()));
    }
    ::close(fd);

    if (ok)
    {
        std::cout << _LOG_CONSOLE_BOLD_TEXT << "frame bus request sent: " << _INFO_CONSOLE_TEXT
                  << line << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }
    else
    {
        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "frame bus request failed: " << _INFO_CONSOLE_TEXT
                  << line << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }
    return ok;
}

bool CFrameBusCapture::read (cv::Mat& frame)
{
    const uint64_t deadline_us = get_time_usec_monotonic() + FRAME_BUS_READ_TIMEOUT_US;

    for (;;)
    {
        if (!m_client.connected())
        {
            if (!m_client.reconnect())
            {
                if (get_time_usec_monotonic() >= deadline_us)
                {
                    return false;
                }
                wait_time_nsec(0, 100000000);   // 100 ms reconnect backoff
                continue;
            }
            m_last_seq = 0;
            sendControlLine("profile=default");
            std::cout << _SUCCESS_CONSOLE_BOLD_TEXT_ << "frame bus connected: " << _INFO_CONSOLE_TEXT
                      << m_socket_path << _NORMAL_CONSOLE_TEXT_ << std::endl;
        }

        de::framebus::FrameView view;
        if (m_client.latest(view))
        {
            if (m_client.producerGone())
            {
                std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "frame bus producer gone - reconnecting"
                          << _NORMAL_CONSOLE_TEXT_ << std::endl;
                m_client.close();
                continue;
            }

            if (view.seq != m_last_seq && view.payload_len != 0)
            {
                m_last_seq = view.seq;
                frame = viewToBgr(view);
                if (frame.empty())
                {
                    continue;
                }

                if (!m_size_logged)
                {
                    m_size_logged = true;
                    if (m_expected_width > 0 && m_expected_height > 0
                        && (frame.cols != m_expected_width || frame.rows != m_expected_height))
                    {
                        std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "WARNING:" << _INFO_CONSOLE_TEXT
                                  << " frame bus delivers " << _ERROR_CONSOLE_TEXT_
                                  << frame.cols << "x" << frame.rows
                                  << _INFO_CONSOLE_TEXT << " not the configured "
                                  << _ERROR_CONSOLE_TEXT_ << m_expected_width << "x" << m_expected_height
                                  << _INFO_CONSOLE_TEXT << " - check framebus.config.json vs camera.desired_input_width/height"
                                  << _NORMAL_CONSOLE_TEXT_ << std::endl;
                    }
                }

                return true;
            }
        }
        else if (m_client.producerGone())
        {
            std::cout << _ERROR_CONSOLE_BOLD_TEXT_ << "frame bus producer gone - reconnecting"
                      << _NORMAL_CONSOLE_TEXT_ << std::endl;
            m_client.close();
            continue;
        }

        if (get_time_usec_monotonic() >= deadline_us)
        {
            return false;
        }
        wait_time_nsec(0, 4000000);   // 4 ms poll slice
    }
}

/** Ring-slot payload -> BGR frame for the tracking pipeline. */
cv::Mat CFrameBusCapture::viewToBgr (const de::framebus::FrameView& view)
{
    if (view.header == nullptr || view.payload == nullptr)
    {
        return cv::Mat();
    }

    const int width  = static_cast<int>(view.header->width);
    const int height = static_cast<int>(view.header->height);
    const int stride = static_cast<int>(view.header->stride);
    if (width <= 0 || height <= 0 || stride < width)
    {
        return cv::Mat();
    }

    switch (view.header->format)
    {
        case de::framebus::FRAME_FORMAT_NV21:
        {
            // Y plane (stride x height) then interleaved VU (stride x height/2)
            if (view.payload_len < static_cast<size_t>(stride) * (height + height / 2))
            {
                return cv::Mat();
            }
            const cv::Mat yuv(height + height / 2, stride, CV_8UC1,
                              const_cast<uint8_t*>(view.payload));
            cv::Mat bgr;
            cv::cvtColor(yuv, bgr, cv::COLOR_YUV2BGR_NV21);
            return stride == width
                   ? bgr
                   : bgr(cv::Rect(0, 0, width, height)).clone();
        }
        case de::framebus::FRAME_FORMAT_YV12:
        {
            if (view.payload_len < static_cast<size_t>(stride) * (height + height / 2))
            {
                return cv::Mat();
            }
            const cv::Mat yuv(height + height / 2, stride, CV_8UC1,
                              const_cast<uint8_t*>(view.payload));
            cv::Mat bgr;
            cv::cvtColor(yuv, bgr, cv::COLOR_YUV2BGR_YV12);
            return stride == width
                   ? bgr
                   : bgr(cv::Rect(0, 0, width, height)).clone();
        }
        case de::framebus::FRAME_FORMAT_GRAY8:
        {
            if (view.payload_len < static_cast<size_t>(stride) * height)
            {
                return cv::Mat();
            }
            const cv::Mat gray(height, stride, CV_8UC1,
                               const_cast<uint8_t*>(view.payload));
            cv::Mat bgr;
            cv::cvtColor(gray, bgr, cv::COLOR_GRAY2BGR);
            return stride == width
                   ? bgr
                   : bgr(cv::Rect(0, 0, width, height)).clone();
        }
        case de::framebus::FRAME_FORMAT_RGBA8888:
        {
            if (view.payload_len < static_cast<size_t>(stride) * height)
            {
                return cv::Mat();
            }
            const cv::Mat rgba(height, stride / 4, CV_8UC4,
                               const_cast<uint8_t*>(view.payload));
            cv::Mat bgr;
            cv::cvtColor(rgba, bgr, cv::COLOR_RGBA2BGR);
            return bgr;
        }
        default:
            return cv::Mat();
    }
}

#endif // DE_ANDROID