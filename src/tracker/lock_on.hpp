#ifndef TRACKER_LOCK_ON_H
#define TRACKER_LOCK_ON_H

/**
 * @brief Lock-on target selection for de_tracker (pure logic, no video).
 *
 * The perception stack publishes confirmed observations that carry a stable
 * "trk" (de_common de_libs/obs.hpp). de_tracker does no filtering of its
 * own: it is told WHICH track to hold and seeds its pixel tracker from that
 * observation's box.
 *
 *   lockTrk(7)       hold track 7 only; if it vanishes and the SAME id
 *                    reappears the pixel tracker is re-seeded on it
 *   lockClass("x")   hold the first confirmed track of class x (lowest id);
 *                    "" means any class. Once chosen it behaves like
 *                    lockTrk; if that track stays absent for
 *                    class_reacquire_frames observation frames the next
 *                    confirmed track of the class is taken
 *   unlock()         hold nothing
 *
 * onObservations() returns true when the pixel tracker has to be (re)started
 * and fills `seed` with the box to start it on (normalized, top-left, 0..1).
 */

#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include "../de_common/de_libs/obs.hpp"
#include "../de_common/helpers/json_nlohmann.hpp"

namespace de
{
namespace tracker
{

struct LockBox
{
    double x = 0, y = 0, w = 0, h = 0;
};

// position and size as fractions of a containing AI box
struct RelativeLockBox
{
    double x = 0, y = 0, w = 0, h = 0;
};

struct LockConfig
{
    int    class_reacquire_frames = 15;   // absent frames before a class lock takes another track
    int    reseed_cooldown_frames = 10;   // min observation frames between re-seeds while the pixel tracker is not (yet) tracking
    bool   ai_enabled = true;
    bool   drift_correction = false;      // re-seed when the pixel tracker centre drifts away from the locked track (ai_priority)
    double drift_distance = 0.2;          // fraction of the image diagonal
};

struct PixelTrackerState
{
    bool   tracking = false;              // pixel tracker currently holds a target
    bool   has_center = false;
    double cx = 0.5, cy = 0.5;            // its centre, normalized 0..1
};

/**
 * Box -> wire array [x,y,w,h]: normalized, TOP-LEFT origin, every value in
 * 0..1 with x+w<=1 and y+h<=1 (the same convention as the obs message).
 */
inline nlohmann::json boxToWire (double x, double y, double w, double h)
{
    auto c01 = [](double v) { return v < 0.0 ? 0.0 : (v > 1.0 ? 1.0 : v); };

    x = c01(x); y = c01(y);
    w = c01(w); h = c01(h);
    if (x + w > 1.0) w = 1.0 - x;
    if (y + h > 1.0) h = 1.0 - y;

    return nlohmann::json::array({x, y, w, h});
}


inline double clampUnit (const double value)
{
    return value < 0.0 ? 0.0 : (value > 1.0 ? 1.0 : value);
}

inline bool boxInsideBox (const LockBox& outer_box, const LockBox& inner_box)
{
    const double eps = 1e-9;
    if (outer_box.w <= 0.0 || outer_box.h <= 0.0) return false;
    if (inner_box.w <= 0.0 || inner_box.h <= 0.0) return false;

    return inner_box.x + eps >= outer_box.x
        && inner_box.y + eps >= outer_box.y
        && inner_box.x + inner_box.w <= outer_box.x + outer_box.w + eps
        && inner_box.y + inner_box.h <= outer_box.y + outer_box.h + eps;
}

inline bool boxToRelative (const LockBox& outer_box, const LockBox& inner_box, RelativeLockBox& relative_box)
{
    if (!boxInsideBox(outer_box, inner_box)) return false;

    relative_box.x = clampUnit((inner_box.x - outer_box.x) / outer_box.w);
    relative_box.y = clampUnit((inner_box.y - outer_box.y) / outer_box.h);
    relative_box.w = clampUnit(inner_box.w / outer_box.w);
    relative_box.h = clampUnit(inner_box.h / outer_box.h);
    if (relative_box.x + relative_box.w > 1.0) relative_box.w = 1.0 - relative_box.x;
    if (relative_box.y + relative_box.h > 1.0) relative_box.h = 1.0 - relative_box.y;
    return true;
}

inline LockBox boxFromRelative (const RelativeLockBox& relative_box, const LockBox& outer_box)
{
    LockBox box;
    box.x = outer_box.x + relative_box.x * outer_box.w;
    box.y = outer_box.y + relative_box.y * outer_box.h;
    box.w = relative_box.w * outer_box.w;
    box.h = relative_box.h * outer_box.h;
    return box;
}


class CLockOn
{
public:
    enum class Mode { NONE, TRK, CLASS };

    void setConfig (const LockConfig& config) { m_config = config; }

    void lockTrk (const int64_t trk)
    {
        m_mode = Mode::TRK;
        m_trk = trk;
        m_class.clear();
        resetTarget();
        clearManualRelative();
    }

    void lockClass (const std::string& cls)
    {
        m_mode = Mode::CLASS;
        m_trk = -1;
        m_class = cls;
        resetTarget();
        clearManualRelative();
    }

    void unlock ()
    {
        m_mode = Mode::NONE;
        m_trk = -1;
        m_class.clear();
        resetTarget();
        clearManualRelative();
    }

    bool locked () const { return m_mode != Mode::NONE; }
    Mode mode () const { return m_mode; }
    int64_t trk () const { return m_trk; }
    const std::string& cls () const { return m_class; }
    bool hasManualRelative () const { return m_has_manual_relative; }
    const RelativeLockBox& manualRelative () const { return m_manual_relative; }

    // "none" | "trk:7" | "class:person" | "class:*" (any)
    std::string describe () const
    {
        switch (m_mode)
        {
        case Mode::TRK:   return "trk:" + std::to_string(m_trk);
        case Mode::CLASS: return m_trk >= 0 ? "trk:" + std::to_string(m_trk) : "class:" + (m_class.empty() ? std::string("*") : m_class);
        default:          return "none";
        }
    }

    /**
     * A manual rect fully inside a confirmed observation keeps that track
     * locked and stores the rect as fractions of the observation box. The
     * smallest containing box wins when boxes overlap. No containing box -
     * or CHIP off - keeps the old manual-rect behaviour: no AI lock.
     */
    bool lockManualRect (const de::ai::ObservationFrame& frame, const LockBox& manual_rect)
    {
        if (!m_config.ai_enabled)
        {
            unlock();
            return false;
        }

        const de::ai::Observation* container = nullptr;
        RelativeLockBox container_relative;
        double container_area = 0.0;

        for (const de::ai::Observation& o : frame.obs)
        {
            if (!o.has_trk) continue;

            const LockBox ai_box {o.x, o.y, o.w, o.h};
            RelativeLockBox relative_box;
            if (!boxToRelative(ai_box, manual_rect, relative_box)) continue;

            const double area = o.w * o.h;
            if (container == nullptr || area < container_area)
            {
                container = &o;
                container_relative = relative_box;
                container_area = area;
            }
        }

        if (container == nullptr)
        {
            unlock();
            return false;
        }

        lockTrk(container->trk);
        m_manual_relative = container_relative;
        m_has_manual_relative = true;
        m_seeded = true;   // the manual rect is already the pixel tracker's seed
        return true;
    }

    bool onObservations (const de::ai::ObservationFrame& frame, const PixelTrackerState& tracker, LockBox& seed)
    {
        if (!m_config.ai_enabled) return false;
        if (m_mode == Mode::NONE) return false;

        if (m_seeded) ++m_frames_since_seed;

        const de::ai::Observation* target = nullptr;

        if (m_mode == Mode::CLASS && (m_trk < 0 || m_absent_frames >= m_config.class_reacquire_frames))
        {
            const de::ai::Observation* pick = nullptr;
            for (const de::ai::Observation& o : frame.obs)
            {
                if (!o.has_trk) continue;
                if (!m_class.empty() && o.cls != m_class) continue;
                if (o.trk == m_trk) continue;
                if (pick == nullptr || o.trk < pick->trk) pick = &o;
            }

            if (pick != nullptr)
            {
                m_trk = pick->trk;
                resetTarget();
                target = pick;
            }
        }

        if (target == nullptr && m_trk >= 0)
        {
            for (const de::ai::Observation& o : frame.obs)
            {
                if (o.has_trk && o.trk == m_trk) { target = &o; break; }
            }
        }

        if (target == nullptr)
        {
            if (m_trk >= 0) { ++m_absent_frames; m_was_absent = true; }
            return false;
        }

        m_absent_frames = 0;

        const LockBox target_seed = seedBoxForObservation(*target);

        bool need = false;
        if (!m_seeded) need = true;
        else if (m_was_absent) need = true;
        else if (!tracker.tracking && m_frames_since_seed >= m_config.reseed_cooldown_frames) need = true;
        else if (tracker.tracking && m_config.drift_correction && tracker.has_center
                 && m_frames_since_seed >= m_config.reseed_cooldown_frames)
        {
            const double dx = (target_seed.x + target_seed.w * 0.5) - tracker.cx;
            const double dy = (target_seed.y + target_seed.h * 0.5) - tracker.cy;
            if (std::sqrt(dx * dx + dy * dy) > std::sqrt(2.0) * m_config.drift_distance) need = true;
        }

        if (!need) return false;

        seed = target_seed;
        m_seeded = true;
        m_was_absent = false;
        m_frames_since_seed = 0;
        return true;
    }

private:
    void resetTarget ()
    {
        m_seeded = false;
        m_was_absent = false;
        m_absent_frames = 0;
        m_frames_since_seed = 0;
    }

    void clearManualRelative ()
    {
        m_has_manual_relative = false;
        m_manual_relative = RelativeLockBox();
    }

    LockBox seedBoxForObservation (const de::ai::Observation& observation) const
    {
        const LockBox ai_box {observation.x, observation.y, observation.w, observation.h};
        if (!m_has_manual_relative) return ai_box;
        return boxFromRelative(m_manual_relative, ai_box);
    }

    LockConfig  m_config;
    Mode        m_mode = Mode::NONE;
    int64_t     m_trk = -1;
    std::string m_class;
    bool        m_seeded = false;
    bool        m_was_absent = false;
    int         m_absent_frames = 0;
    int         m_frames_since_seed = 0;
    bool        m_has_manual_relative = false;
    RelativeLockBox m_manual_relative;
};

constexpr const char* TRACKER_LOCAL_AI_PRIORITY = "ai_priority";

inline void armTrackingLock (CLockOn& lock, const bool ai_priority)
{
    if (ai_priority)
    {
        lock.lockClass("");
    }
    else
    {
        lock.unlock();
    }
}

inline uint32_t aiPriorityToLocalValue (const bool ai_priority)
{
    return ai_priority ? 1u : 0u;
}

inline bool aiPriorityFromLocal (const nlohmann::json& local_config, const bool config_default)
{
    if (!local_config.is_object() || !local_config.contains(TRACKER_LOCAL_AI_PRIORITY)) return config_default;

    const nlohmann::json& value = local_config[TRACKER_LOCAL_AI_PRIORITY];
    if (value.is_boolean()) return value.get<bool>();
    if (value.is_number_integer() || value.is_number_unsigned()) return value.get<int>() != 0;
    return config_default;
}

}
}

#endif
