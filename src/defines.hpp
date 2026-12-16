#ifndef DEFINES_H_
#define DEFINES_H_

#include <limits> 
#include <string>
#include <stdint.h>

#include "./de_common/helpers/shutdown_signal.hpp"

/**
 * @brief configuration file path & name
 * 
 */
inline std::string configName = "de_tracker.config.module.json";
inline std::string localConfigName = "de_tracker.config.local";

/**
 * @brief true when exit status.
 *
 */
inline bool m_exit = false;

inline void resetModuleRunState()
{
    m_exit = false;
    configName = "de_tracker.config.module.json";
    localConfigName = "de_tracker.config.local";
    de::shutdown::g_requested = 0;
}

#endif
