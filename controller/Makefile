# Override SDK_DIR when building on the controller.
SDK_DIR ?= ../third_party/TJ_FX_ROBOT_CONTRL_SDK/contrlSDK100343
CXX ?= g++
CXXFLAGS ?= -std=c++11 -O2 -Wall -Wextra
TARGET ?= build/tianji_check
SOURCES := src/main.cpp src/diagnostics.cpp src/drag.cpp src/ag_startup.cpp src/ag_sdk_bus.cpp src/boot_fault_retry.cpp src/boot_fault_orchestrator.cpp

$(TARGET): $(SOURCES) include/diagnostics.hpp include/drag.hpp include/ag_sdk_bus.hpp include/ag_startup.hpp include/boot_fault_retry.hpp include/boot_fault_orchestrator.hpp
	mkdir -p $(dir $(TARGET))
	$(CXX) $(CXXFLAGS) -DCMPL_LIN -Iinclude -I$(SDK_DIR) $(SOURCES) -L$(SDK_DIR) -lMarvinSDK -Wl,-rpath,$(abspath $(SDK_DIR)) -o $@

.PHONY: clean status-test
.PHONY: boot-retry-test
boot-retry-test: src/boot_fault_retry.cpp src/boot_fault_orchestrator.cpp src/diagnostics.cpp ../tests/test_boot_fault_retry.cpp ../tests/test_boot_fault_orchestrator.cpp ../tests/test_boot_diagnostics.cpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) -Iinclude src/boot_fault_retry.cpp ../tests/test_boot_fault_retry.cpp -o build/test_boot_fault_retry
	./build/test_boot_fault_retry
	$(CXX) $(CXXFLAGS) -Iinclude src/boot_fault_retry.cpp src/boot_fault_orchestrator.cpp ../tests/test_boot_fault_orchestrator.cpp -o build/test_boot_fault_orchestrator
	./build/test_boot_fault_orchestrator
	$(CXX) $(CXXFLAGS) -DCMPL_LIN -Iinclude -I$(SDK_DIR) src/boot_fault_retry.cpp src/diagnostics.cpp ../tests/test_boot_diagnostics.cpp -o build/test_boot_diagnostics
	./build/test_boot_diagnostics
clean:
	rm -f $(TARGET)

status-test: build/test_status_server
	./build/test_status_server

build/test_status_server: src/status_server.cpp include/status_server.hpp ../tests/test_status_server.cpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) -pthread -Iinclude src/status_server.cpp ../tests/test_status_server.cpp -o $@

PASSIVE_DIR := ../src/robot_integration/body/tianji/passive
DRAG_CORE_DIR := src

.PHONY: observer observer-test
.PHONY: ag-test
ag-test: src/ag_startup.cpp include/ag_startup.hpp ../tests/test_ag_startup.cpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) -Iinclude src/ag_startup.cpp ../tests/test_ag_startup.cpp -o build/test_ag_startup
	./build/test_ag_startup

observer: build/button_observer

build/button_observer: experiments/button_observer.cpp $(PASSIVE_DIR)/state.cpp $(PASSIVE_DIR)/state.hpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) -I$(PASSIVE_DIR) -I$(SDK_DIR) experiments/button_observer.cpp $(PASSIVE_DIR)/state.cpp -o $@

observer-test: $(PASSIVE_DIR)/state.cpp $(PASSIVE_DIR)/state.hpp ../tests/test_tianji_passive.cpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) -I$(PASSIVE_DIR) -I$(SDK_DIR) ../tests/test_tianji_passive.cpp $(PASSIVE_DIR)/state.cpp -o build/test_tianji_passive
	./build/test_tianji_passive

# Watch the live FX/DCSS stream and simulate button presses for field
# testing; passive only, never touches the SDK.
.PHONY: button-sim
button-sim: experiments/button_sim.cpp $(PASSIVE_DIR)/state.cpp $(PASSIVE_DIR)/state.hpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) -I$(PASSIVE_DIR) -I$(SDK_DIR) experiments/button_sim.cpp $(PASSIVE_DIR)/state.cpp -o build/button_sim

# Connect, clear arm/servo faults, report, release; never enables or
# moves anything. Needs the SDK library like drag-service does.
.PHONY: arm-clear
arm-clear: build/arm_clear

build/arm_clear: experiments/arm_clear.cpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) -DCMPL_LIN -I$(SDK_DIR) experiments/arm_clear.cpp -L$(SDK_DIR) -lMarvinSDK -Wl,-rpath,$(abspath $(SDK_DIR)) -o $@

.PHONY: drag-service drag-test
drag-service: build/button_drag_service

build/button_drag_service: experiments/button_drag_service.cpp $(DRAG_CORE_DIR)/drag_service.cpp src/drag.cpp src/session_marker.cpp src/ag_async_bus.cpp src/ag_recovery.cpp src/shared_telemetry.cpp src/status_server.cpp src/telemetry_capture.cpp src/telemetry_snapshot.cpp src/ag_monitor.cpp include/ag_async_bus.hpp include/ag_recovery.hpp include/shared_telemetry.hpp include/session_marker.hpp include/drag_service.hpp include/drag.hpp $(PASSIVE_DIR)/state.cpp $(PASSIVE_DIR)/state.hpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) -pthread -DCMPL_LIN -Iinclude -I$(DRAG_CORE_DIR) -I$(PASSIVE_DIR) -I$(SDK_DIR) experiments/button_drag_service.cpp $(DRAG_CORE_DIR)/drag_service.cpp src/drag.cpp src/session_marker.cpp src/ag_async_bus.cpp src/ag_recovery.cpp src/shared_telemetry.cpp src/status_server.cpp src/telemetry_capture.cpp src/telemetry_snapshot.cpp src/ag_monitor.cpp $(PASSIVE_DIR)/state.cpp -L$(SDK_DIR) -lMarvinSDK -Wl,-rpath,$(abspath $(SDK_DIR)) -o $@

drag-test: $(DRAG_CORE_DIR)/drag_service.cpp include/drag_service.hpp ../tests/test_drag_service.cpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) -Iinclude -I$(PASSIVE_DIR) -I$(SDK_DIR) ../tests/test_drag_service.cpp $(DRAG_CORE_DIR)/drag_service.cpp -o build/test_drag_service
	./build/test_drag_service

.PHONY: ag-monitor-test
ag-monitor-test: src/ag_monitor.cpp include/ag_monitor.hpp ../tests/test_ag_monitor.cpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) -Iinclude src/ag_monitor.cpp ../tests/test_ag_monitor.cpp -o build/test_ag_monitor
	./build/test_ag_monitor

.PHONY: session-marker-test
session-marker-test: src/session_marker.cpp include/session_marker.hpp ../tests/test_session_marker.cpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) -Iinclude src/session_marker.cpp ../tests/test_session_marker.cpp -o build/test_session_marker
	./build/test_session_marker

.PHONY: telemetry-snapshot-test
telemetry-snapshot-test: src/telemetry_snapshot.cpp include/telemetry_snapshot.hpp ../tests/test_telemetry_snapshot.cpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) -Iinclude src/telemetry_snapshot.cpp ../tests/test_telemetry_snapshot.cpp -o build/test_telemetry_snapshot
	./build/test_telemetry_snapshot

.PHONY: telemetry-capture-test
telemetry-capture-test: src/telemetry_capture.cpp src/telemetry_snapshot.cpp src/ag_monitor.cpp ../tests/test_telemetry_capture.cpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) -Iinclude -I$(SDK_DIR) src/telemetry_capture.cpp src/telemetry_snapshot.cpp src/ag_monitor.cpp ../tests/test_telemetry_capture.cpp -o build/test_telemetry_capture
	./build/test_telemetry_capture

.PHONY: telemetry-service-test
telemetry-service-test: src/telemetry_service.cpp src/telemetry_capture.cpp src/telemetry_snapshot.cpp src/ag_monitor.cpp ../tests/test_telemetry_service.cpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) -Iinclude -I$(SDK_DIR) src/telemetry_service.cpp src/telemetry_capture.cpp src/telemetry_snapshot.cpp src/ag_monitor.cpp ../tests/test_telemetry_service.cpp -o build/test_telemetry_service
	./build/test_telemetry_service

.PHONY: telemetry-readonly
telemetry-readonly: build/telemetry_readonly

build/telemetry_readonly: experiments/telemetry_readonly.cpp src/telemetry_sdk.cpp src/telemetry_service.cpp src/telemetry_capture.cpp src/telemetry_snapshot.cpp src/status_server.cpp src/ag_monitor.cpp src/ag_sdk_bus.cpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) -pthread -DCMPL_LIN -Iinclude -I$(SDK_DIR) $^ -L$(SDK_DIR) -lMarvinSDK -Wl,-rpath,$(abspath $(SDK_DIR)) -o $@
