#include <iostream>
#include <string>

#include "../src/defines.hpp"

#define ASSERT_TRUE(condition, message) \
    do { \
        if (!(condition)) { \
            std::cerr << "FAIL: " << message << std::endl; \
            return 1; \
        } \
    } while (0)

int main()
{
    m_exit = true;
    configName = "first-config.json";
    localConfigName = "first.local";
    de::shutdown::g_requested = 1;

    resetModuleRunState();

    ASSERT_TRUE(!m_exit, "m_exit resets");
    ASSERT_TRUE(configName == "de_tracker.config.module.json", "config path resets");
    ASSERT_TRUE(localConfigName == "de_tracker.config.local", "local config path resets");
    ASSERT_TRUE(de::shutdown::g_requested == 0, "shutdown request resets");

    m_exit = true;
    configName = "second-config.json";
    de::shutdown::g_requested = 1;
    resetModuleRunState();

    ASSERT_TRUE(!m_exit, "m_exit resets on a second start");
    ASSERT_TRUE(configName == "de_tracker.config.module.json", "config path resets on a second start");
    ASSERT_TRUE(de::shutdown::g_requested == 0, "shutdown request resets on a second start");

    std::cout << "test_module_run_state passed" << std::endl;
    return 0;
}
