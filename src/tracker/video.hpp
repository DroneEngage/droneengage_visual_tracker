#ifndef VIDEO_H
#define VIDEO_H

#include <string>

// Headers for V4L2
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/videodev2.h>

#ifdef DE_ANDROID
#include <opencv2/core.hpp>
#include "../de_common/de_framebus/frame_bus_client.hpp"
#endif

namespace de
{
namespace tracker
{

class CVideo
{

    public:
    
        /**
         * @brief Wrapper for the ioctl system call that handles interrupted system calls.
         *
         * This function repeatedly calls ioctl until it either succeeds or fails for a reason
         * other than being interrupted by a signal (EINTR). This is useful for ensuring that
         * transient interruptions do not cause the operation to fail.
         *
         * @param fh      File handle on which to perform the ioctl operation.
         * @param request Device-dependent request code.
         * @param arg     Pointer to memory containing arguments for the ioctl request.
         * @return        Result of the ioctl call. Returns -1 on error, otherwise returns the result of ioctl.
         */
        static inline int xioctl(int fh, unsigned long request, void *arg) {
            int r;
            do {
                r = ioctl(fh, request, arg);
            } while (-1 == r && EINTR == errno);
            return r;
        }

        static bool getVideoResolution(const std::string& video_device_path, unsigned int& width, unsigned int& height);
        static bool getMaxSupportedResolution(const std::string& video_device_path, unsigned int& max_width, unsigned int& max_height);

        static int findVideoDeviceIndex(const std::string& targetDeviceName);

    private:

        static std::string trim(const std::string& str);
};

#ifdef DE_ANDROID
/**
 * @brief Android frame source (AN-0204): the frame bus replaces V4L2 -
 *        the app camera service owns a shared-memory ring behind a Unix
 *        socket (de_common CFrameBusClient, AN-0196/AN-0197). read()
 *        polls the newest slot and hands out a BGR cv::Mat so the
 *        tracking pipeline sees the same frame shape a V4L2 read gave
 *        it. The default camera profile is requested on every
 *        (re)connect by writing "profile=default" on the bus control
 *        channel.
 */
class CFrameBusCapture
{
    public:

        /**
         * @brief Remember the producer socket and try the first connect.
         *        A failed connect is not fatal - the bus comes up with the
         *        unit and ordering is not guaranteed, so read() keeps
         *        retrying like a re-created v4l2loopback device on Linux.
         */
        bool open (const std::string& socket_path);

        void close ();

        /**
         * @brief true while the consumer socket is connected - the
         *        mapped ring is readable. A dead producer leaves it
         *        closed until read() reconnects.
         */
        bool isOpen () const;

        /**
         * @brief The configured camera.width/height so a mismatch with
         *        the producer's frame size is logged once.
         */
        inline void setExpectedSize (const int width, const int height)
        {
            m_expected_width = width;
            m_expected_height = height;
        }

        /**
         * @brief Copy the newest ring slot into frame as BGR, waiting up
         *        to the internal timeout for a fresh seq. Reconnects
         *        when the producer went away.
         * @return false on timeout - the caller counts consecutive
         *         failures like empty V4L2 reads.
         */
        bool read (cv::Mat& frame);

    private:

        bool sendControlLine (const std::string& line);
        static cv::Mat viewToBgr (const de::framebus::FrameView& view);

        de::framebus::CFrameBusClient m_client;
        std::string m_socket_path;
        uint64_t m_last_seq = 0;
        int m_expected_width = 0;
        int m_expected_height = 0;
        bool m_size_logged = false;
};
#endif // DE_ANDROID

}
}

#endif
