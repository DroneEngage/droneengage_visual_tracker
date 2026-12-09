#ifndef OVERLAY_TARGET_ROUTER_HPP_
#define OVERLAY_TARGET_ROUTER_HPP_

/**
 * @file overlay_target_router.hpp
 * @brief CA-0124: overlay target selection for a tracker whose frame
 *        source can move between cameras.
 *
 * The routed camera id is authoritative: when the frame source names a
 * camera, tracker overlay shapes belong on that camera even when the
 * static config still names another target. The CA-0024 configured
 * target remains the fallback for sources that cannot name a camera,
 * so the legacy empty-target behavior is unchanged when no cam_id
 * exists.
 *
 * COverlayTargetRouter remembers the last target emitted by the facade.
 * A target change reports the previous target once so the caller can
 * remove the tracker shapes from the camera that no longer feeds the
 * tracker before drawing them on the new camera.
 */

#include <string>

namespace de
{
namespace tracker
{

inline std::string resolveRoutedOverlayTarget(
    const std::string& source_cam_id,
    const std::string& legacy_overlay_target)
{
    if (!source_cam_id.empty()) return source_cam_id;
    return legacy_overlay_target;
}

struct OverlayTargetTransition
{
    std::string target;
    std::string previous_target;
    bool changed = false;
};

class COverlayTargetRouter
{
    public:

        OverlayTargetTransition update (const std::string& target)
        {
            if (!m_initialized)
            {
                m_initialized = true;
                m_target = target;
                return {target, "", false};
            }

            if (target == m_target)
            {
                return {target, "", false};
            }

            const std::string previous_target = m_target;
            m_target = target;
            return {target, previous_target, true};
        }

    private:

        bool m_initialized = false;
        std::string m_target;
};

} // namespace tracker
} // namespace de

#endif
