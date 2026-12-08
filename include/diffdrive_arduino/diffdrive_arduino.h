#pragma once

#include <cstring>
#include <exception>
#include "rclcpp/rclcpp.hpp"

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "config.h"
#include "wheel.h"
#include "range.h"
#include "battery.h"
#include "battery_interfaces.h"
#include "arduino_comms.h"

using hardware_interface::return_type;

class DiffDriveArduino
 : public hardware_interface::SystemInterface
{

public:
  DiffDriveArduino();

  CallbackReturn on_init(const hardware_interface::HardwareComponentInterfaceParams & params) override;

  std::vector<hardware_interface::StateInterface::ConstSharedPtr> on_export_state_interfaces() override;

  std::vector<hardware_interface::CommandInterface::SharedPtr> on_export_command_interfaces() override;

  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:

  void initializeArduino();
  bool ensureArduinoConnected();
  void handleRuntimeSerialError(const std::exception &error);
  void resetWheelCommands();

  bool battery_current_measured_ = false;
  Config cfg_;
  ArduinoComms arduino_;

  Wheel l_wheel_;
  Wheel r_wheel_;
  StateInterfaceBindings state_bindings_;
  hardware_interface::CommandInterface::SharedPtr left_command_;
  hardware_interface::CommandInterface::SharedPtr right_command_;

  Range range_f_l_;
  Range range_f_r_;
  Range range_b_l_;
  Range range_b_r_;

  Battery battery_;
  BatteryInterfaces battery_interfaces_;

  rclcpp::Logger logger_;

  std::chrono::time_point<std::chrono::steady_clock> time_;
  bool encoders_initialized_ = false;
  bool runtime_reconnect_enabled_ = false;
  std::chrono::steady_clock::time_point next_reconnect_attempt_{};

  int voltage_mv = 0, current_ma = 0, free_mem_bytes = 0;
  int front_right = 0, front_left = 0, back_right = 0, back_left = 0; // centimeters

  int bat_cnt_ = 0;
  int print_cnt_ = 0;
  bool compact_trace_ = false;
  std::chrono::steady_clock::time_point trace_time_{};
  std::chrono::steady_clock::time_point health_time_{};
  std::chrono::steady_clock::time_point sonar_time_{};
};
