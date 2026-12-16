CXX = g++
CXXFLAGS = -std=c++17 -Wall -Wextra -g
OPENCV_CFLAGS := $(shell pkg-config --cflags opencv4 2>/dev/null || echo -I/usr/include/opencv4)
OPENCV_LIBS := $(shell pkg-config --libs opencv4 2>/dev/null || echo -lopencv_tracking -lopencv_video -lopencv_imgproc -lopencv_core)
TARGETS = test_lock_on test_capabilities test_tracker_sim test_tracker_hold test_camera_orientation test_cam_id test_framebus_connect_log test_overlay_target test_module_run_state

.PHONY: all clean test

all: $(TARGETS)

test_lock_on: test_lock_on.cpp ../src/tracker/lock_on.hpp
	$(CXX) $(CXXFLAGS) -o $@ test_lock_on.cpp

test_capabilities: test_capabilities.cpp ../src/tracker/tracker_capabilities.hpp ../src/de_common/de_databus/cap_schema.cpp
	$(CXX) $(CXXFLAGS) -I../src -o $@ test_capabilities.cpp ../src/de_common/de_databus/cap_schema.cpp

test_tracker_sim: test_tracker_sim.cpp ../src/tracker/tracker_sim.cpp ../src/tracker/tracker_sim.hpp ../src/tracker/frame_source.hpp
	$(CXX) $(CXXFLAGS) -I../src $(OPENCV_CFLAGS) -o $@ test_tracker_sim.cpp \
		../src/tracker/tracker_sim.cpp \
		../src/de_common/de_sim/de_sim_context.cpp \
		../src/de_common/de_sim/de_sensor_driver_base.cpp \
		../src/de_common/de_sim/de_sim_feed.cpp \
		../src/de_common/de_sim/de_truth_writer.cpp \
		../src/de_common/helpers/helpers.cpp \
		-lpthread $(OPENCV_LIBS)

# DE-0279: the real CTracker over the sim frame source - feed-gap hold,
# dead-camera stop and the first-frame retry. Built with DE_SIM_BUILD=1.
test_tracker_hold: test_tracker_hold.cpp ../src/tracker/tracker.cpp ../src/tracker/tracker_sim.cpp ../src/tracker/tracker_sim.hpp ../src/tracker/frame_source.hpp ../src/tracker/tracker.hpp
	$(CXX) $(CXXFLAGS) -DDE_SIM_BUILD=1 -I../src $(OPENCV_CFLAGS) -o $@ test_tracker_hold.cpp \
		../src/tracker/tracker.cpp \
		../src/tracker/tracker_sim.cpp \
		../src/de_common/de_sim/de_sim_context.cpp \
		../src/de_common/de_sim/de_sensor_driver_base.cpp \
		../src/de_common/de_sim/de_sim_feed.cpp \
		../src/de_common/de_sim/de_truth_writer.cpp \
		../src/de_common/helpers/helpers.cpp \
		-lpthread $(OPENCV_LIBS)

test_camera_orientation: test_camera_orientation.cpp ../src/tracker/camera_orientation.hpp
	$(CXX) $(CXXFLAGS) -o $@ test_camera_orientation.cpp

test_module_run_state: test_module_run_state.cpp ../src/defines.hpp
	$(CXX) $(CXXFLAGS) -I../src -o $@ test_module_run_state.cpp

# CA-0089: the channel reply's cam_id, the route-change swap, and the
# nameless-source default the `cam` wire field is built on.
test_cam_id: test_cam_id.cpp ../src/tracker/framebus_channel.hpp ../src/tracker/frame_source.hpp
	$(CXX) $(CXXFLAGS) -I../src $(OPENCV_CFLAGS) -o $@ test_cam_id.cpp -lpthread

# CA-0124: the routed cam_id wins the overlay target; route changes
# report the previous camera once so its persistent shapes are removed.
test_overlay_target: test_overlay_target.cpp ../src/tracker/overlay_target_router.hpp
	$(CXX) $(CXXFLAGS) -o $@ test_overlay_target.cpp

test_framebus_connect_log: test_framebus_connect_log.cpp ../src/tracker/tracker.cpp ../src/tracker/tracker.hpp ../src/tracker/frame_source_v4l2.cpp ../src/tracker/video.cpp ../src/tracker/video.hpp ../src/tracker/framebus_channel.hpp ../src/de_common/de_framebus/frame_bus_client.cpp ../src/de_common/helpers/helpers.cpp
	$(CXX) $(CXXFLAGS) -I../src $(OPENCV_CFLAGS) -o $@ test_framebus_connect_log.cpp \
		../src/tracker/tracker.cpp \
		../src/tracker/frame_source_v4l2.cpp \
		../src/tracker/video.cpp \
		../src/de_common/de_framebus/frame_bus_client.cpp \
		../src/de_common/helpers/helpers.cpp \
		-lpthread $(OPENCV_LIBS)

test: $(TARGETS)
	./test_lock_on
	./test_capabilities
	./test_tracker_sim
	./test_tracker_hold
	./test_camera_orientation
	./test_cam_id
	./test_framebus_connect_log
	./test_overlay_target
	./test_module_run_state

clean:
	rm -f $(TARGETS)
