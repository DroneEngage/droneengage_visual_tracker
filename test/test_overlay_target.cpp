/**
 * @file test_overlay_target.cpp
 * @brief CA-0124: the overlay target follows the camera that feeds the
 *        tracker. The routed cam_id wins over the static legacy target,
 *        a move cam0 -> cam1 -> cam0 reports the camera to clean up,
 *        and a source with no cam_id keeps the legacy target (including
 *        the legacy empty target).
 *
 * Build & run:  make -C test && ./test/test_overlay_target
 */

#include <iostream>
#include <string>

#include "../src/tracker/overlay_target_router.hpp"

static bool expect(const bool condition, const char *what) {
  if (!condition) {
    std::cerr << "FAILED: " << what << std::endl;
  }
  return condition;
}

static bool test_routed_cam_id_wins() {
  std::cout << "Testing: routed cam_id wins over the static target..."
            << std::endl;
  bool ok = true;
  ok &= expect(de::tracker::resolveRoutedOverlayTarget("cam1", "legacy") ==
                   "cam1",
               "cam1 wins over the configured fallback");
  ok &= expect(de::tracker::resolveRoutedOverlayTarget("cam0", "") == "cam0",
               "cam0 wins over the empty fallback");
  std::cout << (ok ? "passed" : "FAILED") << std::endl;
  return ok;
}

static bool test_no_cam_id_keeps_legacy_target() {
  std::cout << "Testing: no cam_id keeps the legacy overlay behavior..."
            << std::endl;
  bool ok = true;
  ok &= expect(de::tracker::resolveRoutedOverlayTarget("", "DE-TRK") ==
                   "DE-TRK",
               "configured legacy target is the fallback");
  ok &= expect(de::tracker::resolveRoutedOverlayTarget("", "").empty(),
               "empty legacy target stays empty");
  std::cout << (ok ? "passed" : "FAILED") << std::endl;
  return ok;
}

static bool test_route_change_cleanup_targets() {
  std::cout << "Testing: cam0 -> cam1 -> cam0 target transitions..."
            << std::endl;
  bool ok = true;
  de::tracker::COverlayTargetRouter router;

  de::tracker::OverlayTargetTransition transition =
      router.update(de::tracker::resolveRoutedOverlayTarget("cam0", ""));
  ok &= expect(transition.target == "cam0", "initial target is cam0");
  ok &= expect(!transition.changed, "initial target is not a change");
  ok &= expect(transition.previous_target.empty(),
               "initial target has no cleanup target");

  transition = router.update(de::tracker::resolveRoutedOverlayTarget("cam1", ""));
  ok &= expect(transition.target == "cam1", "route to cam1 targets cam1");
  ok &= expect(transition.changed, "route to cam1 is a target change");
  ok &= expect(transition.previous_target == "cam0",
               "route to cam1 cleans cam0");

  transition = router.update(de::tracker::resolveRoutedOverlayTarget("cam1", ""));
  ok &= expect(transition.target == "cam1", "cam1 remains the target");
  ok &= expect(!transition.changed, "same camera is not a target change");

  transition = router.update(de::tracker::resolveRoutedOverlayTarget("cam0", ""));
  ok &= expect(transition.target == "cam0", "route back targets cam0");
  ok &= expect(transition.changed, "route back is a target change");
  ok &= expect(transition.previous_target == "cam1",
               "route back cleans cam1");

  std::cout << (ok ? "passed" : "FAILED") << std::endl;
  return ok;
}

int main() {
  bool ok = true;
  ok &= test_routed_cam_id_wins();
  ok &= test_no_cam_id_keeps_legacy_target();
  ok &= test_route_change_cleanup_targets();

  if (ok) {
    std::cout << std::endl << "ALL TESTS PASSED" << std::endl;
    return 0;
  }
  std::cout << std::endl << "TESTS FAILED" << std::endl;
  return 1;
}
