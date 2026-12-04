#ifndef TRACKER_CAMERA_ORIENTATION_H
#define TRACKER_CAMERA_ORIENTATION_H

/**
 * @brief Camera mount orientation mapping for de_tracker (pure logic).
 *
 * tracking.camera_orientation says how the camera is physically rotated
 * on its mount. onTrack() works on a centred image offset (-0.5..0.5,
 * +x right, +y down); applyCameraOrientation() rotates that offset into
 * the mount-corrected frame before flip and direction corrections.
 */

#include <cstdint>

#define DEF_TRACK_ORIENTATION_DEG_0 0
#define DEF_TRACK_ORIENTATION_DEG_90 1
#define DEF_TRACK_ORIENTATION_DEG_180 2
#define DEF_TRACK_ORIENTATION_DEG_270 3

namespace de
{
namespace tracker
{

/**
 * Rotate a centred image offset by the camera mount orientation.
 * (x,y) -> (delta_x,delta_y); each 90-step is (x,y) -> (y,-x), so 270 is
 * (-y,x) - a rotation, not a mirror (CA-0088). Returns false on an
 * unknown orientation; the outputs then pass through unrotated.
 */
inline bool applyCameraOrientation(const uint16_t orientation,
                                   const double x, const double y,
                                   double &delta_x, double &delta_y)
{
    switch (orientation)
    {
    case DEF_TRACK_ORIENTATION_DEG_0:
        delta_x = x;
        delta_y = y;
        return true;

    case DEF_TRACK_ORIENTATION_DEG_90:
        delta_x = y;
        delta_y = -x;
        return true;

    case DEF_TRACK_ORIENTATION_DEG_180:
        delta_x = -x;
        delta_y = -y;
        return true;

    case DEF_TRACK_ORIENTATION_DEG_270:
        delta_x = -y;
        delta_y = x;
        return true;

    default:
        delta_x = x;
        delta_y = y;
        return false;
    }
}

} // namespace tracker
} // namespace de

#endif
