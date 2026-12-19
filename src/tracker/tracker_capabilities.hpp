#ifndef TRACKER_CAPABILITIES_H
#define TRACKER_CAPABILITIES_H

/**
 * @brief The "visual_tracker" capability advert (de.cap/1) of de_tracker,
 * built as a pure function so it can be validated against
 * de_common's capValidateAdvert in a unit test.
 */

#include <string>
#include <vector>

#include "../de_common/helpers/json_nlohmann.hpp"
#include "../de_common/de_databus/cap_schema.hpp"

namespace de
{
namespace tracker
{

// "visual_tracker" capability wire names (de.cap/1): one definition
// shared by the advert, the invoke handler and publishState() - a
// free-text typo would compile and break the contract silently.
constexpr const char* TRK_CAP_ACTION_START  = "start";
constexpr const char* TRK_CAP_ACTION_STOP   = "stop";
constexpr const char* TRK_CAP_ACTION_LOCK   = "lock";
constexpr const char* TRK_CAP_ACTION_UNLOCK = "unlock";
constexpr const char* TRK_CAP_ACTION_TRACK  = "track";
constexpr const char* TRK_CAP_CLASS         = "class";
constexpr const char* TRK_CAP_TRK           = "trk";
constexpr const char* TRK_CAP_CAM           = "cam";
constexpr const char* TRK_CAP_CAM_ID        = "cam_id";
constexpr const char* TRK_CAP_TARGET        = "target";
constexpr const char* TRK_CAP_X             = "x";
constexpr const char* TRK_CAP_Y             = "y";
constexpr const char* TRK_CAP_W             = "w";
constexpr const char* TRK_CAP_H             = "h";
constexpr const char* TRK_CAP_TRACKING      = "tracking";
constexpr const char* TRK_CAP_AI            = "ai";
constexpr const char* TRK_CAP_AI_PRIORITY   = "ai_priority";
constexpr const char* TRK_CAP_LOCK          = "lock";

/**
 * @brief The de.cap namespace of a visual_tracker advert: one per cam_id,
 * so several trackers on one unit (e.g. RGB + IR) each own a namespace.
 * "visual_tracker_" + the cam_id lower-cased with every char outside
 * [a-z0-9_] mapped to '_' (the de.cap name grammar has no '.'), capped at
 * CAP_NAME_MAX_LEN. An empty cam_id gives the bare "visual_tracker".
 * (MP-0217: a mission track step pins the tracker whose cam_id matches
 * the confirming observation.)
 */
inline std::string visualTrackerNamespace (const std::string& cam_id)
{
  std::string ns = "visual_tracker";
  if (cam_id.empty()) return ns;
  ns += '_';
  for (const char c : cam_id)
  {
    if (ns.size() >= CAP_NAME_MAX_LEN) break;
    const char l = (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c;
    const bool ok = (l >= 'a' && l <= 'z') || (l >= '0' && l <= '9') || l == '_';
    ns += ok ? l : '_';
  }
  return ns;
}

inline nlohmann::json buildVisualTrackerState (const std::string& cam_id,
                                               const std::string& tracking,
                                               const std::string& ai,
                                               const std::string& lock,
                                               const bool ai_priority)
{
  return nlohmann::json::object({
      {TRK_CAP_CAM_ID, cam_id},
      {TRK_CAP_TRACKING, tracking},
      {TRK_CAP_AI, ai},
      {TRK_CAP_AI_PRIORITY, ai_priority},
      {TRK_CAP_LOCK, lock}});
}

inline nlohmann::json buildVisualTrackerAdvert (const std::string& version,
                                                const std::vector<std::string>& ai_class_names,
                                                const std::string& cam_id = "")
{
  using Json_de = nlohmann::json;

  de::comm::CCapParam class_param = de::comm::CCapParam(de::comm::CAP_TYPE_STRING)
      .set("required", true).desc("class to search for");
  if (!ai_class_names.empty()) {
    class_param = de::comm::CCapParam(de::comm::CAP_TYPE_ENUM)
        .set("required", true)
        .values(ai_class_names).desc("class to search for");
  }

  const de::comm::CCapParam cam_param = de::comm::CCapParam(de::comm::CAP_TYPE_STRING)
      .optional().desc("cam_id routing hint; must match this tracker when present");

  de::comm::CCapAdvert advert;
  advert.reset(visualTrackerNamespace(cam_id), "droneengage_visual_tracker", version);

  advert.action(TRK_CAP_ACTION_START, de::comm::CCapAction()
      .desc("enable AI recognition and search for a class")
      .param(TRK_CAP_CLASS, class_param));

  advert.action(TRK_CAP_ACTION_STOP, de::comm::CCapAction()
      .desc("disable AI recognition"));

  advert.action(TRK_CAP_ACTION_LOCK, de::comm::CCapAction()
      .desc("hold a perceived track: by track id, or the first confirmed track of a class")
      .param(TRK_CAP_TRK,   de::comm::CCapParam(de::comm::CAP_TYPE_INT)
          .optional().desc("track id from the observation stream"))
      .param(TRK_CAP_CLASS, de::comm::CCapParam(de::comm::CAP_TYPE_STRING)
          .optional().desc("class label; empty = any class"))
      .param(TRK_CAP_CAM,   cam_param));

  advert.action(TRK_CAP_ACTION_UNLOCK, de::comm::CCapAction()
      .desc("stop holding a track")
      .param(TRK_CAP_CAM, cam_param));

  const auto box_field = [](const double lo) {
      return de::comm::CCapParam(de::comm::CAP_TYPE_NUMBER)
          .set("required", true).min(lo).max(1.0).getJSON();
  };
  advert.action(TRK_CAP_ACTION_TRACK, de::comm::CCapAction()
      .desc("track a region of the video frame")
      .param(TRK_CAP_TARGET, de::comm::CCapParam(de::comm::CAP_TYPE_OBJECT)
          .set("required", true).desc("normalized box, x,y top-left in 0..1")
          .fields({
              {TRK_CAP_X, box_field(0.0)},
              {TRK_CAP_Y, box_field(0.0)},
              {TRK_CAP_W, box_field(0.01)},
              {TRK_CAP_H, box_field(0.01)}})));

  advert.state(TRK_CAP_CAM_ID, de::comm::CCapParam(de::comm::CAP_TYPE_STRING)
      .defaultValue(cam_id).desc("cam_id of the stream this tracker holds locks on"));
  advert.state(TRK_CAP_TRACKING, de::comm::CCapParam(de::comm::CAP_TYPE_ENUM)
      .values({"lost", "detected", "enabled", "stopped", "config"}));
  advert.state(TRK_CAP_AI, de::comm::CCapParam(de::comm::CAP_TYPE_ENUM)
      .values({"lost", "detected", "enabled", "disabled"}));
  advert.state(TRK_CAP_AI_PRIORITY, de::comm::CCapParam(de::comm::CAP_TYPE_BOOL)
      .desc("true when the tracker may use AI observations"));
  advert.state(TRK_CAP_LOCK, de::comm::CCapParam(de::comm::CAP_TYPE_STRING)
      .desc("none | trk:<id> | class:<label> | class:*"));

  return advert.getJSON();
}

}
}

#endif
