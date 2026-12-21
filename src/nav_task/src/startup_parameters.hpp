#pragma once
#include "core.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>

namespace amr {
// The gateway and watchdog must use the same window throughout an episode.
inline rcl_interfaces::msg::ParameterDescriptor startup_only() {
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  return descriptor;
}
inline BlackoutWindow declare_window(rclcpp::Node &node) {
  const BlackoutWindow defaults;
  return {node.declare_parameter<double>("blackout_start_s", defaults.begin,
                                         startup_only()),
          node.declare_parameter<double>("blackout_end_s", defaults.end,
                                         startup_only())};
}
} // namespace amr
