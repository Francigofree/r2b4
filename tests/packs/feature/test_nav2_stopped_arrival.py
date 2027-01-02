"""The configured native checker needs measured rest and mission tolerances.

Only a ROS node and GoalChecker plugin are created, with no controller,
device, navigation action, or motor capability.
"""
import math
import subprocess

import pytest

from rig import ROOT
from r2b4_navigation.navigation_bridge import controller_goal_parameters


def test_native_arrival_rejects_crossing_a_finite_yaw_window_while_moving(tmp_path):
    from tools.nav2_planner import _navigation_environment, _paths

    prefix = ROOT / "runtime/deps/nav2-planner"
    if not (prefix / "lib/libstopped_goal_checker.so").is_file():
        pytest.skip("Requires the installed native Nav2 prefix")
    env = _navigation_environment(_paths(ROOT), ROOT)
    env.update(ROS_DOMAIN_ID="196", ROS_LOG_DIR=str(tmp_path / "ros_logs"))
    (tmp_path / "arrival.cpp").write_text(r'''
#include <iostream>
#include <cmath>
#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "pluginlib/class_loader.hpp"
#include "nav2_core/goal_checker.hpp"
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("controller_server");
  const auto plugin = node->declare_parameter<std::string>("goal_checker.plugin", "");
  pluginlib::ClassLoader<nav2_core::GoalChecker> loader("nav2_core", "nav2_core::GoalChecker");
  auto checker = loader.createSharedInstance(plugin);
  checker->initialize(node, "goal_checker", nullptr);
  const auto update = node->set_parameters_atomically({
    rclcpp::Parameter("goal_checker.xy_goal_tolerance", std::stod(argv[1])),
    rclcpp::Parameter("goal_checker.yaw_goal_tolerance", std::stod(argv[2]))});
  if (!update.successful) return 2;
  geometry_msgs::msg::Pose goal, pose;
  goal.orientation.w = pose.orientation.w = 1.;
  geometry_msgs::msg::Twist speed;
  auto reached = [&]() {checker->reset(); return checker->isGoalReached(pose, goal, speed);};
  speed.angular.z = .35;
  std::cout << reached() << ' '; // Passing through the goal is not arrival.
  speed.angular.z = 0.;
  std::cout << reached() << ' ';
  pose.orientation.z = std::sin(.03 / 2.);
  pose.orientation.w = std::cos(.03 / 2.);
  std::cout << reached() << ' '; // Dynamic mission tolerance, not YAML default.
  pose = goal; speed.linear.x = .1;
  std::cout << reached() << '\n';
  checker.reset(); node.reset(); rclcpp::shutdown();
}
''')
    (tmp_path / "CMakeLists.txt").write_text('''
cmake_minimum_required(VERSION 3.16)
project(arrival_probe LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 17)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(pluginlib REQUIRED)
find_package(nav2_core REQUIRED)
add_executable(arrival arrival.cpp)
target_link_directories(arrival PRIVATE "@PREFIX@")
ament_target_dependencies(arrival rclcpp rclcpp_lifecycle pluginlib nav2_core)
'''.replace("@PREFIX@", str(prefix / "lib")))
    cmake = str(prefix / "bin/cmake")
    build = tmp_path / "build"
    for command in ([cmake, "-S", str(tmp_path), "-B", str(build),
                     "-DCMAKE_C_COMPILER=/usr/bin/gcc", "-DCMAKE_CXX_COMPILER=/usr/bin/g++"],
                    [cmake, "--build", str(build), "--parallel", "1"]):
        result = subprocess.run(command, env=env, capture_output=True, text=True, timeout=120)
        assert result.returncode == 0, result.stderr[-4000:]
    xy, yaw = controller_goal_parameters(dict(mode="NAVIGATE", goal=[0., 0., math.radians(10)],
        goal_tolerance_m=.08, yaw_tolerance_rad=math.radians(1)))
    result = subprocess.run([str(build / "arrival"), str(xy), str(yaw), "--ros-args", "--params-file",
        str(ROOT / "conf/nav2_planner.yaml")], env=env, capture_output=True, text=True, timeout=15)
    assert result.returncode == 0, result.stderr
    assert result.stdout.split() == ["0", "1", "0", "0"]
