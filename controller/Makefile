# Override SDK_DIR when building on the controller.
SDK_DIR ?= ../third_party/TJ_FX_ROBOT_CONTRL_SDK/contrlSDK100343
CXX ?= g++
CXXFLAGS ?= -std=c++11 -O2 -Wall -Wextra
INCLUDES := $(addprefix -Iinclude/,$(sort $(notdir $(wildcard include/*))))
HEADERS := $(wildcard include/*/*.hpp)
# Local development retains the SDK directory by default. Release builds set
# SDK_RPATH to a quoted literal $ORIGIN/../lib in a clean build tree.
SDK_RPATH ?= $(abspath $(SDK_DIR))
SDK_LINK := -L$(SDK_DIR) -lMarvinSDK -Wl,--enable-new-dtags,-rpath,'$(SDK_RPATH)'
TARGET ?= build/tianji_check
SOURCES := src/startup/main.cpp src/startup/diagnostics.cpp src/startup/boot_fault_retry.cpp src/startup/boot_fault_orchestrator.cpp

$(TARGET): $(SOURCES) include/startup/diagnostics.hpp include/startup/boot_fault_retry.hpp include/startup/boot_fault_orchestrator.hpp
	mkdir -p $(dir $(TARGET))
	$(CXX) $(CXXFLAGS) -DCMPL_LIN $(INCLUDES) -I$(SDK_DIR) $(SOURCES) $(SDK_LINK) -o $@

.PHONY: clean status-test
.PHONY: boot-retry-test
boot-retry-test: src/startup/boot_fault_retry.cpp src/startup/boot_fault_orchestrator.cpp src/startup/diagnostics.cpp ../tests/test_boot_fault_retry.cpp ../tests/test_boot_fault_orchestrator.cpp ../tests/test_boot_diagnostics.cpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) $(INCLUDES) src/startup/boot_fault_retry.cpp ../tests/test_boot_fault_retry.cpp -o build/test_boot_fault_retry
	./build/test_boot_fault_retry
	$(CXX) $(CXXFLAGS) $(INCLUDES) src/startup/boot_fault_retry.cpp src/startup/boot_fault_orchestrator.cpp ../tests/test_boot_fault_orchestrator.cpp -o build/test_boot_fault_orchestrator
	./build/test_boot_fault_orchestrator
	$(CXX) $(CXXFLAGS) -DCMPL_LIN $(INCLUDES) -I$(SDK_DIR) src/startup/boot_fault_retry.cpp src/startup/diagnostics.cpp ../tests/test_boot_diagnostics.cpp -o build/test_boot_diagnostics
	./build/test_boot_diagnostics
clean:
	rm -f $(TARGET)

status-test: build/test_status_server
	./build/test_status_server

build/test_status_server: src/telemetry/status_server.cpp include/telemetry/status_server.hpp include/control/schedule_trace.hpp ../tests/test_status_server.cpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) -pthread $(INCLUDES) src/telemetry/status_server.cpp ../tests/test_status_server.cpp -o $@

PASSIVE_DIR := ../src/robot_integration/body/tianji/passive
DRAG_CORE_DIR := src/drag
CONTROL_SOURCES := src/control/control_dispatch.cpp src/control/control_protocol.cpp src/control/control_server.cpp src/control/control_arbiter.cpp src/control/control_coordinator.cpp src/control/control_executor.cpp src/control/control_limits.cpp src/control/control_sdk.cpp src/control/control_motion_sdk.cpp

.PHONY: observer observer-test
.PHONY: ag-test
ag-test: src/gripper/ag_startup.cpp include/gripper/ag_startup.hpp ../tests/test_ag_startup.cpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) $(INCLUDES) src/gripper/ag_startup.cpp ../tests/test_ag_startup.cpp -o build/test_ag_startup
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

# Supervised single attempt per arm; does not restore drag.
.PHONY: arm-clear arm-clear-test
arm-clear: build/arm_clear

build/arm_clear: experiments/arm_clear.cpp src/startup/arm_clear_once.cpp include/startup/arm_clear_once.hpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) -pthread -DCMPL_LIN -Iinclude/startup -I$(SDK_DIR) $(filter %.cpp,$^) $(SDK_LINK) -o $@

arm-clear-test: build/test_arm_clear_once
	./build/test_arm_clear_once

build/test_arm_clear_once: ../tests/test_arm_clear_once.cpp src/startup/arm_clear_once.cpp include/startup/arm_clear_once.hpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) -Iinclude/startup $(filter %.cpp,$^) -o $@

.PHONY: drag-service drag-test
drag-service: build/button_drag_service

build/button_drag_service: src/control/service_runtime.cpp $(CONTROL_SOURCES) $(HEADERS) experiments/button_drag_service.cpp $(DRAG_CORE_DIR)/drag_service.cpp $(DRAG_CORE_DIR)/drag_fault_recovery.cpp src/drag/drag.cpp src/common/session_marker.cpp src/gripper/ag_async_bus.cpp src/gripper/ag_recovery.cpp src/telemetry/shared_telemetry.cpp src/telemetry/status_server.cpp src/telemetry/telemetry_capture.cpp src/telemetry/telemetry_snapshot.cpp src/gripper/ag_monitor.cpp include/gripper/ag_async_bus.hpp include/gripper/ag_recovery.hpp include/telemetry/shared_telemetry.hpp include/common/session_marker.hpp include/drag/drag_service.hpp include/drag/drag.hpp $(PASSIVE_DIR)/state.cpp $(PASSIVE_DIR)/state.hpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) -pthread -DCMPL_LIN $(INCLUDES) -I$(DRAG_CORE_DIR) -I$(PASSIVE_DIR) -I$(SDK_DIR) src/control/service_runtime.cpp experiments/button_drag_service.cpp $(DRAG_CORE_DIR)/drag_service.cpp $(DRAG_CORE_DIR)/drag_fault_recovery.cpp src/drag/drag.cpp src/common/session_marker.cpp src/gripper/ag_async_bus.cpp src/gripper/ag_recovery.cpp src/telemetry/shared_telemetry.cpp src/telemetry/status_server.cpp src/telemetry/telemetry_capture.cpp src/telemetry/telemetry_snapshot.cpp src/gripper/ag_monitor.cpp $(CONTROL_SOURCES) $(PASSIVE_DIR)/state.cpp $(SDK_LINK) -o $@

drag-test: $(DRAG_CORE_DIR)/drag_service.cpp $(DRAG_CORE_DIR)/drag_fault_recovery.cpp src/control/control_arbiter.cpp include/drag/drag_service.hpp ../tests/test_drag_service.cpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) $(INCLUDES) -I$(PASSIVE_DIR) -I$(SDK_DIR) ../tests/test_drag_service.cpp $(DRAG_CORE_DIR)/drag_service.cpp $(DRAG_CORE_DIR)/drag_fault_recovery.cpp src/control/control_arbiter.cpp -o build/test_drag_service
	./build/test_drag_service

.PHONY: ag-monitor-test
ag-monitor-test: src/gripper/ag_monitor.cpp include/gripper/ag_monitor.hpp ../tests/test_ag_monitor.cpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) $(INCLUDES) src/gripper/ag_monitor.cpp ../tests/test_ag_monitor.cpp -o build/test_ag_monitor
	./build/test_ag_monitor

.PHONY: session-marker-test
.PHONY: reboot-recovery-test
reboot-recovery-test:
	mkdir -p build
	$(CXX) $(CXXFLAGS) $(INCLUDES) ../tests/test_reboot_recovery.cpp -o build/test_reboot_recovery
	./build/test_reboot_recovery

session-marker-test: src/common/session_marker.cpp include/common/session_marker.hpp ../tests/test_session_marker.cpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) $(INCLUDES) src/common/session_marker.cpp ../tests/test_session_marker.cpp -o build/test_session_marker
	./build/test_session_marker

.PHONY: telemetry-snapshot-test
telemetry-snapshot-test: src/telemetry/telemetry_snapshot.cpp include/telemetry/telemetry_snapshot.hpp ../tests/test_telemetry_snapshot.cpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) $(INCLUDES) src/telemetry/telemetry_snapshot.cpp ../tests/test_telemetry_snapshot.cpp -o build/test_telemetry_snapshot
	./build/test_telemetry_snapshot

.PHONY: telemetry-capture-test
telemetry-capture-test: src/telemetry/telemetry_capture.cpp src/telemetry/telemetry_snapshot.cpp src/gripper/ag_monitor.cpp ../tests/test_telemetry_capture.cpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) $(INCLUDES) -I$(SDK_DIR) src/telemetry/telemetry_capture.cpp src/telemetry/telemetry_snapshot.cpp src/gripper/ag_monitor.cpp ../tests/test_telemetry_capture.cpp -o build/test_telemetry_capture
	./build/test_telemetry_capture

.PHONY: telemetry-service-test
telemetry-service-test: src/telemetry/telemetry_service.cpp src/telemetry/telemetry_capture.cpp src/telemetry/telemetry_snapshot.cpp src/gripper/ag_monitor.cpp ../tests/test_telemetry_service.cpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) $(INCLUDES) -I$(SDK_DIR) src/telemetry/telemetry_service.cpp src/telemetry/telemetry_capture.cpp src/telemetry/telemetry_snapshot.cpp src/gripper/ag_monitor.cpp ../tests/test_telemetry_service.cpp -o build/test_telemetry_service
	./build/test_telemetry_service

.PHONY: shared-telemetry-test
shared-telemetry-test: src/telemetry/shared_telemetry.cpp src/telemetry/status_server.cpp src/telemetry/telemetry_capture.cpp src/telemetry/telemetry_snapshot.cpp src/gripper/ag_monitor.cpp src/gripper/ag_recovery.cpp src/gripper/ag_async_bus.cpp src/common/session_marker.cpp src/control/service_runtime.cpp ../tests/test_shared_telemetry.cpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) -pthread -DCMPL_LIN $(INCLUDES) -I$(SDK_DIR) $^ -o build/test_shared_telemetry
	./build/test_shared_telemetry

.PHONY: telemetry-readonly
telemetry-readonly: build/telemetry_readonly

build/telemetry_readonly: experiments/telemetry_readonly.cpp src/telemetry/telemetry_sdk.cpp src/telemetry/telemetry_service.cpp src/telemetry/telemetry_capture.cpp src/telemetry/telemetry_snapshot.cpp src/telemetry/status_server.cpp src/gripper/ag_monitor.cpp src/gripper/ag_sdk_bus.cpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) -pthread -DCMPL_LIN $(INCLUDES) -I$(SDK_DIR) $^ $(SDK_LINK) -o $@

# Candidate control components; these tests do not connect to the robot.
.PHONY: control-test
control-test:
	mkdir -p build
	$(CXX) $(CXXFLAGS) $(INCLUDES) src/control/control_protocol.cpp ../tests/test_control_protocol.cpp -o build/test_control_protocol
	./build/test_control_protocol
	$(CXX) $(CXXFLAGS) $(INCLUDES) src/control/control_arbiter.cpp ../tests/test_control_arbiter.cpp -o build/test_control_arbiter
	./build/test_control_arbiter
	$(CXX) $(CXXFLAGS) -pthread $(INCLUDES) src/control/control_server.cpp ../tests/test_control_server.cpp -o build/test_control_server
	./build/test_control_server

.PHONY: control-coordinator-test
control-coordinator-test:
	mkdir -p build
	$(CXX) $(CXXFLAGS) $(INCLUDES) src/control/control_coordinator.cpp src/control/control_arbiter.cpp src/control/control_protocol.cpp ../tests/test_control_coordinator.cpp -o build/test_control_coordinator
	./build/test_control_coordinator

.PHONY: control-executor-test
control-executor-test:
	mkdir -p build
	$(CXX) $(CXXFLAGS) $(INCLUDES) src/control/control_executor.cpp ../tests/test_control_executor.cpp -o build/test_control_executor
	./build/test_control_executor

.PHONY: control-limits-test
control-limits-test:
	mkdir -p build
	$(CXX) $(CXXFLAGS) $(INCLUDES) src/control/control_limits.cpp src/control/control_executor.cpp ../tests/test_control_limits.cpp -o build/test_control_limits
	./build/test_control_limits

.PHONY: control-motion-sdk-test
control-motion-sdk-test:
	mkdir -p build
	$(CXX) $(CXXFLAGS) -DCMPL_LIN $(INCLUDES) -I$(PASSIVE_DIR) -I$(SDK_DIR) src/control/control_motion_sdk.cpp src/control/control_sdk.cpp src/control/control_executor.cpp src/control/control_arbiter.cpp src/control/control_coordinator.cpp src/control/control_protocol.cpp src/drag/drag_service.cpp src/drag/drag_fault_recovery.cpp src/common/session_marker.cpp src/telemetry/telemetry_capture.cpp src/telemetry/telemetry_snapshot.cpp src/gripper/ag_monitor.cpp src/gripper/ag_startup.cpp src/gripper/ag_recovery.cpp src/gripper/ag_async_bus.cpp src/drag/drag.cpp ../tests/test_control_motion_sdk.cpp -o build/test_control_motion_sdk
	./build/test_control_motion_sdk

.PHONY: control-pipeline-test
control-pipeline-test:
	mkdir -p build
	$(CXX) $(CXXFLAGS) -pthread $(INCLUDES) -I$(PASSIVE_DIR) src/control/control_dispatch.cpp src/control/control_server.cpp src/control/control_coordinator.cpp src/control/control_arbiter.cpp src/control/control_protocol.cpp src/control/service_runtime.cpp src/drag/drag_service.cpp src/drag/drag_fault_recovery.cpp ../tests/test_control_pipeline.cpp -o build/test_control_pipeline
	./build/test_control_pipeline

.PHONY: d3-runtime-test
d3-runtime-test:
	mkdir -p build
	$(CXX) $(CXXFLAGS) -pthread $(INCLUDES) -DCMPL_LIN -I$(SDK_DIR) -I$(PASSIVE_DIR) src/control/control_dispatch.cpp src/control/control_server.cpp src/control/control_coordinator.cpp src/control/control_arbiter.cpp src/control/control_protocol.cpp src/control/service_runtime.cpp src/drag/drag_service.cpp src/drag/drag_fault_recovery.cpp src/telemetry/shared_telemetry.cpp src/telemetry/status_server.cpp src/telemetry/telemetry_capture.cpp src/telemetry/telemetry_snapshot.cpp src/gripper/ag_monitor.cpp src/gripper/ag_recovery.cpp src/gripper/ag_async_bus.cpp src/common/session_marker.cpp ../tests/test_d3_runtime.cpp -o build/test_d3_runtime
	./build/test_d3_runtime

.PHONY: ag-recovery-test
ag-recovery-test:
	mkdir -p build
	$(CXX) $(CXXFLAGS) -DCMPL_LIN $(INCLUDES) -I$(SDK_DIR) src/gripper/ag_recovery.cpp src/gripper/ag_async_bus.cpp src/common/session_marker.cpp ../tests/test_ag_recovery.cpp -o build/test_ag_recovery
	./build/test_ag_recovery

.PHONY: drag-fault-recovery-test
drag-fault-recovery-test:
	mkdir -p build
	$(CXX) $(CXXFLAGS) $(INCLUDES) src/drag/drag_fault_recovery.cpp ../tests/test_drag_fault_recovery.cpp -o build/test_drag_fault_recovery
	./build/test_drag_fault_recovery

.PHONY: service-runtime-test
service-runtime-test:
	mkdir -p build
	$(CXX) $(CXXFLAGS) $(INCLUDES) src/control/service_runtime.cpp ../tests/test_service_runtime.cpp -o build/test_service_runtime
	./build/test_service_runtime
