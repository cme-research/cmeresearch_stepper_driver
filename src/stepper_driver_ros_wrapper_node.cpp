/*
Copyright (C) 2025 Christian Ehrmann
SPDX-License-Identifier: GPL-3.0-only

This program is free software: you can redistribute it and/or modify
it under the terms of the GNU General Public License as published by
the Free Software Foundation, version 3 of the License.

This program is distributed in the hope that it will be useful,
but WITHOUT ANY WARRANTY; without even the implied warranty of
MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
GNU General Public License for more details.

You should have received a copy of the GNU General Public License
along with this program.  If not, see <https://www.gnu.org/licenses/>.
*/

#include <cstdlib>

#include "cmeresearch_stepper_driver/stepper_driver_ros_wrapper.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int exit_code = EXIT_SUCCESS;
  {
    auto node = rclcpp::Node::make_shared("stepper_bricklet");
    cmeresearch_stepper_driver::SilentStepperDriverWrapper stepper(node);
    if (stepper.initialize()) {
      rclcpp::spin(node);
    } else {
      RCLCPP_ERROR(node->get_logger(), "Failed to initialize the stepper driver");
      exit_code = EXIT_FAILURE;
    }
    // The wrapper (and with it the hardware driver) is destroyed here, while
    // rclcpp is still up, so the motor is stopped before shutdown completes.
  }
  rclcpp::shutdown();
  return exit_code;
}
