/**
 * @file test_camera_orientation.cpp
 * @brief standalone tests for src/tracker/camera_orientation.hpp (camera
 *        mount orientation mapping, CA-0088).
 *
 * Build & run:  make -C test && ./test/test_camera_orientation
 */

#include <cmath>
#include <iostream>
#include <vector>

#include "../src/tracker/camera_orientation.hpp"

#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)

#define ASSERT_NEAR(a, b) ASSERT_TRUE(std::fabs((a) - (b)) < 1e-9)

using de::tracker::applyCameraOrientation;

static bool apply_n(const uint16_t orientation, int times,
                    const double x, const double y,
                    double &delta_x, double &delta_y)
{
    double cx = x, cy = y;
    for (int i = 0; i < times; ++i)
    {
        if (!applyCameraOrientation(orientation, cx, cy, delta_x, delta_y))
        {
            return false;
        }
        cx = delta_x;
        cy = delta_y;
    }
    delta_x = cx;
    delta_y = cy;
    return true;
}

bool test_deg0_90_180_unchanged ()
{
    std::cout << "Testing: the 0, 90 and 180 mappings stay as before..." << std::endl;

    const double x = 0.3, y = -0.2;
    double dx, dy;

    ASSERT_TRUE(applyCameraOrientation(DEF_TRACK_ORIENTATION_DEG_0, x, y, dx, dy));
    ASSERT_NEAR(dx, 0.3); ASSERT_NEAR(dy, -0.2);          // (x, y)

    ASSERT_TRUE(applyCameraOrientation(DEF_TRACK_ORIENTATION_DEG_90, x, y, dx, dy));
    ASSERT_NEAR(dx, -0.2); ASSERT_NEAR(dy, -0.3);         // (y, -x)

    ASSERT_TRUE(applyCameraOrientation(DEF_TRACK_ORIENTATION_DEG_180, x, y, dx, dy));
    ASSERT_NEAR(dx, -0.3); ASSERT_NEAR(dy, 0.2);          // (-x, -y)

    std::cout << "passed" << std::endl;
    return true;
}

bool test_deg270_is_deg90_three_times ()
{
    std::cout << "Testing: 270 equals the 90 mapping applied three times..." << std::endl;

    const std::vector<std::pair<double, double>> points = {
        {0.3, -0.2}, {-0.5, 0.5}, {0.0, 0.0}, {0.123, 0.456}, {-0.49, -0.01}
    };

    for (const auto &p : points)
    {
        double d270_x, d270_y, d90x3_x, d90x3_y;
        ASSERT_TRUE(applyCameraOrientation(DEF_TRACK_ORIENTATION_DEG_270, p.first, p.second, d270_x, d270_y));
        ASSERT_TRUE(apply_n(DEF_TRACK_ORIENTATION_DEG_90, 3, p.first, p.second, d90x3_x, d90x3_y));
        ASSERT_NEAR(d270_x, d90x3_x);
        ASSERT_NEAR(d270_y, d90x3_y);
    }

    // and the concrete case the bug flipped: 270 is (-y, x)
    double dx, dy;
    ASSERT_TRUE(applyCameraOrientation(DEF_TRACK_ORIENTATION_DEG_270, 0.3, -0.2, dx, dy));
    ASSERT_NEAR(dx, 0.2); ASSERT_NEAR(dy, 0.3);           // (-y, x)

    std::cout << "passed" << std::endl;
    return true;
}

bool test_invalid_orientation ()
{
    std::cout << "Testing: an unknown orientation reports false, unrotated..." << std::endl;

    double dx = 9, dy = 9;
    ASSERT_TRUE(!applyCameraOrientation(4, 0.3, -0.2, dx, dy));
    ASSERT_NEAR(dx, 0.3); ASSERT_NEAR(dy, -0.2);

    std::cout << "passed" << std::endl;
    return true;
}

int main ()
{
    bool ok = true;

    ok &= test_deg0_90_180_unchanged();
    ok &= test_deg270_is_deg90_three_times();
    ok &= test_invalid_orientation();

    if (ok)
    {
        std::cout << std::endl << "ALL TESTS PASSED" << std::endl;
        return 0;
    }

    std::cout << std::endl << "TESTS FAILED" << std::endl;
    return 1;
}
