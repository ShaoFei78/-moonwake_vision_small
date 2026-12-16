CXX ?= g++
CXXFLAGS ?= -std=c++17 -Wall -Wextra
# 固件源码在 ESP-IDF 工程里；这里只做 PC 端单元测试，不重复一份源码。
FIRMWARE_MAIN ?= firmware/buoy_detect/main
BUILD ?= build

.PHONY: test test-protocol test-hsv test-hsv-cross test-mission test-channel test-camera test-tracker test-control test-vision test-sil test-python clean

test: test-protocol test-hsv test-hsv-cross test-mission test-channel test-camera test-tracker test-control test-vision test-sil test-python

test-protocol:
	@mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) -I $(FIRMWARE_MAIN) \
		firmware/test/test_protocol_v29_host.cpp \
		$(FIRMWARE_MAIN)/boat_proto_v29.cpp -o $(BUILD)/test_protocol_v29
	./$(BUILD)/test_protocol_v29

test-hsv:
	@mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) -I $(FIRMWARE_MAIN) \
		firmware/test/test_hsv_criteria_host.cpp -o $(BUILD)/test_hsv_criteria
	./$(BUILD)/test_hsv_criteria

test-hsv-cross:
	@mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) -I $(FIRMWARE_MAIN) \
		firmware/test/hsv_accept_dump.cpp -o $(BUILD)/hsv_accept_dump
	./$(BUILD)/hsv_accept_dump > $(BUILD)/hsv_accept_dump.txt
	python3 tools/test_hsv_cross.py $(BUILD)/hsv_accept_dump.txt

test-mission:
	@mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) -I $(FIRMWARE_MAIN) \
		firmware/test/test_mission_host.cpp \
		$(FIRMWARE_MAIN)/boat_mission.cpp \
		$(FIRMWARE_MAIN)/boat_proto_v29.cpp -o $(BUILD)/test_mission
	./$(BUILD)/test_mission

test-channel:
	@mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) -I $(FIRMWARE_MAIN) \
		firmware/test/test_channel_host.cpp \
		$(FIRMWARE_MAIN)/boat_channel.cpp -o $(BUILD)/test_channel
	./$(BUILD)/test_channel

test-camera:
	@mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) -I $(FIRMWARE_MAIN) \
		firmware/test/test_camera_host.cpp -o $(BUILD)/test_camera
	./$(BUILD)/test_camera

test-tracker:
	@mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) -I $(FIRMWARE_MAIN) \
		firmware/test/test_tracker_host.cpp -o $(BUILD)/test_tracker
	./$(BUILD)/test_tracker

test-control:
	@mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) -I $(FIRMWARE_MAIN) \
		firmware/test/test_control_core_host.cpp \
		$(FIRMWARE_MAIN)/boat_control_core.cpp \
		$(FIRMWARE_MAIN)/boat_mission.cpp \
		$(FIRMWARE_MAIN)/boat_proto_v29.cpp -o $(BUILD)/test_control_core
	./$(BUILD)/test_control_core

test-vision:
	@mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) -I $(FIRMWARE_MAIN) \
		firmware/test/test_vision_core_host.cpp \
		$(FIRMWARE_MAIN)/boat_vision_core.cpp \
		$(FIRMWARE_MAIN)/boat_channel.cpp -o $(BUILD)/test_vision_core
	./$(BUILD)/test_vision_core

test-sil:
	@mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) -I $(FIRMWARE_MAIN) \
		firmware/test/test_mission_sil.cpp \
		$(FIRMWARE_MAIN)/boat_control_core.cpp \
		$(FIRMWARE_MAIN)/boat_mission.cpp \
		$(FIRMWARE_MAIN)/boat_proto_v29.cpp -o $(BUILD)/test_mission_sil
	./$(BUILD)/test_mission_sil

test-python:
	python3 tools/protocol_v29.py
	python3 tools/test_hsv_core.py
	python3 tools/boat_serial_tool.py --self-test
	python3 tools/calibrate_camera.py --self-test

clean:
	rm -rf $(BUILD)
