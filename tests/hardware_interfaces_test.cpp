/*
Verify that Lyrical's owned interfaces carry real driver feedback and commands.

A pseudo-terminal emulates Arduino replies while the hardware plugin activates,
reads encoders/sonars/battery, accepts wheel commands and deactivates. No robot
or ROS graph is required. From the repository root, after sourcing ROS Lyrical:

    cmake -S . -B /tmp/diffdrive-build -DBUILD_TESTING=ON
    cmake --build /tmp/diffdrive-build
    ctest --test-dir /tmp/diffdrive-build -R hardware_interfaces_test --output-on-failure

A successful run passes all assertions. A mismatch reports the failed interface
or wire command and returns a nonzero status.
*/
#include "diffdrive_arduino/diffdrive_arduino.h"

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fcntl.h>
#include <future>
#include <iostream>
#include <limits>
#include <poll.h>
#include <stdexcept>
#include <unistd.h>

namespace
{
void require(bool ok, const char * message)
{
  if (!ok) throw std::runtime_error(message);
}

struct Firmware
{
  int master = -1;
  std::string device;

  Firmware()
  {
    master = posix_openpt(O_RDWR | O_NOCTTY | O_CLOEXEC);
    require(master >= 0, "Cannot open pseudo-terminal");
    require(grantpt(master) == 0 && unlockpt(master) == 0, "Cannot initialize PTY");
    device = ptsname(master);
  }
  ~Firmware() { if (master >= 0) ::close(master); }

  void reply(const std::string & expected, const std::string & response)
  {
    std::string command;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (command.empty() || command.back() != '\r') {
      require(std::chrono::steady_clock::now() < deadline, "Firmware command timed out");
      pollfd descriptor{master, POLLIN, 0};
      if (::poll(&descriptor, 1, 50) <= 0) continue;
      char ch;
      require(::read(master, &ch, 1) == 1, "Firmware read failed");
      command += ch;
    }
    if (command != expected) {
      throw std::runtime_error("Expected wire command '" + expected + "', got '" + command + "'");
    }
    require(::write(master, response.data(), response.size()) ==
      static_cast<ssize_t>(response.size()), "Firmware reply failed");
  }
};
}

int main()
{
  try {
    Firmware firmware;
    DiffDriveArduino hardware;
    hardware_interface::HardwareComponentInterfaceParams params;
    params.hardware_info.name = "test_arduino";
    params.hardware_info.type = "system";
    params.hardware_info.hardware_parameters = {
      {"left_wheel_name", "left"}, {"right_wheel_name", "right"},
      {"loop_rate", "20"}, {"device", firmware.device}, {"baud_rate", "115200"},
      {"timeout", "100"}, {"enc_counts_per_rev", "100"}, {"wheels_pwm_factor", "10"},
      {"battery_name", "main_battery"}, {"battery_num_cells", "4"},
      {"battery_technology", "4"}, {"battery_design_capacity", "20"}};
    require(hardware.on_init(params) == hardware_interface::CallbackReturn::SUCCESS, "Init failed");
    auto states = hardware.on_export_state_interfaces();
    auto commands = hardware.on_export_command_interfaces();
    require(states.size() == 16 && commands.size() == 2, "Interface count changed");
    require(commands[0]->get_name() == "left/velocity", "Wrong left command name");
    require(commands[1]->get_name() == "right/velocity", "Wrong right command name");
    auto state = [&](const std::string & name) {
      for (const auto & handle : states) {
        if (handle->get_name() == name) return handle->get_optional<double>().value();
      }
      throw std::runtime_error("Missing state: " + name);
    };
    require(state("left/position") == 0.0, "Initial position is not zero");
    auto emulator = std::async(std::launch::async, [&] {
      firmware.reply("\r", "* OK\r");
      firmware.reply("u 30:20:0:100\r", "u OK\r");
      firmware.reply("m 0 0\r", "m OK\r");
      firmware.reply("e\r", "e 1000 2000\r");
      for (int i = 0; i < 11; ++i) {
        firmware.reply("e\r", "e 1025 1950\r");
        if (i == 10) firmware.reply("h\r", "h 12500 250 4096\r");
        firmware.reply("p\r", "p 10 20 30 255\r");
      }
      firmware.reply("m 15 -20\r", "m OK\r");
      firmware.reply("m 0 0\r", "m OK\r"); // non-finite commands
      firmware.reply("m 0 0\r", "m OK\r"); // deactivation
    });
    const rclcpp_lifecycle::State previous;
    require(hardware.on_activate(previous) == hardware_interface::CallbackReturn::SUCCESS, "Activate failed");
    for (int i = 0; i < 11; ++i) {
      hardware.read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.05));
      if (i == 0) require(state("left/velocity") > 0, "Velocity did not reach exported handle");
    }
    require(std::abs(state("left/position") - std::acos(-1.0) / 2) < 1e-9, "Left position stale");
    require(std::abs(state("right/position") + std::acos(-1.0)) < 1e-9, "Right position stale");
    require(state("sonar_F_L/range") == 0.2, "Sonar handle stale");
    require(std::isinf(state("sonar_B_L/range")), "No-return sonar conversion lost");
    require(state("main_battery/battery_voltage") == 12.5, "Battery voltage stale");
    require(state("main_battery/battery_current") == -0.25, "Battery current stale");
    require(commands[0]->set_value(1.5) && commands[1]->set_value(-2.0), "Cannot set commands");
    hardware.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.05));
    require(commands[0]->set_value(std::numeric_limits<double>::quiet_NaN()) &&
      commands[1]->set_value(std::numeric_limits<double>::infinity()), "Cannot set nonfinite commands");
    hardware.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.05));
    require(hardware.on_deactivate(previous) == hardware_interface::CallbackReturn::SUCCESS, "Deactivate failed");
    require(commands[0]->get_optional<double>().value() == 0.0, "Left command not reset");
    require(commands[1]->get_optional<double>().value() == 0.0, "Right command not reset");
    require(state("left/velocity") == 0.0, "Stopped velocity stale");
    emulator.get();
    return 0;
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
