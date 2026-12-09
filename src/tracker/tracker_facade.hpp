#ifndef TRACKER_FACADE_MODULE_H
#define TRACKER_FACADE_MODULE_H


#include "../de_common/helpers/json_nlohmann.hpp"

using Json_de = nlohmann::json;

#include <mutex>

#include "../de_common/de_databus/de_facade_base.hpp"
#include "../de_common/de_databus/messages.hpp"
#include "overlay_target_router.hpp"




namespace de
{
namespace tracker
{
    class CTracker_Facade : public de::comm::CFacade_Base
    {
        public:
            //https://stackoverflow.com/questions/1008019/c-singleton-design-pattern
            static CTracker_Facade& getInstance()
            {
                static CTracker_Facade instance;

                return instance;
            }

            CTracker_Facade(CTracker_Facade const&)         = delete;
            void operator=(CTracker_Facade const&)          = delete;

        
        private:

            CTracker_Facade()
            {
            };

        public:
            
            ~CTracker_Facade ()
            {
                
            };
                

        public:
           
            void sendTrackingTargetsLocation(const std::string& target_party_id, const Json_de targets_location, const Json_de extra = Json_de::object()) const;
            void sendTrackingTargetStatus(const std::string& target_party_id, const int status) const;
            void sendTrackingConfig(const std::string& target_party_id) const;
            void sendCameraOverlayRect(const std::string& target_party_id, const float& x, const float& y, const float& w, const float& h) const;
            void sendCameraOverlayCrosshair(const std::string& target_party_id, const float& cx, const float& cy, const float& arm) const;
            void sendCameraOverlayText(const std::string& target_party_id, const float& x, const float& y, const float& text_height, const std::string& text) const;
            void sendCameraOverlayRemoveRect(const std::string& target_party_id) const;
            void sendCameraOverlayRemoveText(const std::string& target_party_id) const;
            void sendCameraOverlayRemove(const std::string& target_party_id) const;
            void sendAIRecognitionAction(const Json_de& cmd) const;

            /**
             * CA-0124: reconcile the overlay target with the camera the
             * tracker reads now. On a change this removes the tracker
             * shapes from the previous camera once and forces the next
             * rect/crosshair/text update to a full SET_SHAPE.
             */
            std::string syncOverlayTarget() const;

        protected:

            /// stamps the resolved overlay target `t`; a "" target leaves
            /// the message untouched = legacy draw-on-all-cameras
            void applyOverlayTarget(Json_de& message, const std::string& overlay_target) const;

            /// stamps the frame source's cam_id `cam` (CA-0089); "" leaves
            /// the message untouched = the wire old receivers parse today
            void applySourceCamId(Json_de& message) const;

        private:

            std::string syncOverlayTargetLocked(const std::string& target_party_id) const;
            void sendCameraOverlayRemoveAllToTarget(const std::string& target_party_id,
                                                    const std::string& overlay_target) const;

            mutable std::mutex m_overlay_mutex;
            mutable de::tracker::COverlayTargetRouter m_overlay_target_router;
            mutable uint32_t m_overlay_send_count = 0;
            mutable uint32_t m_overlay_crosshair_send_count = 0;
            mutable uint32_t m_overlay_text_send_count = 0;

    };
}
}


#endif