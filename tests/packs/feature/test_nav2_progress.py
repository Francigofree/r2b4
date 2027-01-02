"""Exercise the installed progress plugin with the production parameters.

Only a lifecycle node and plugin are created; the ROS clock is advanced
directly without a controller, action, runtime, device, or motor capability.
"""
import math
import subprocess

import pytest

from rig import ROOT


def test_native_progress_counts_finite_yaw_and_preserves_coverage_stall(tmp_path):
    from tools.nav2_planner import _navigation_environment, _paths
    from r2b4_navigation.navigation_bridge import controller_progress_angle

    prefix = ROOT / "runtime/deps/nav2-planner"
    if not (prefix / "lib/libpose_progress_checker.so").is_file():
        pytest.skip("Requires the installed native Nav2 prefix")
    env = _navigation_environment(_paths(ROOT), ROOT)
    env.update(ROS_DOMAIN_ID="197", ROS_LOG_DIR=str(tmp_path / "ros_logs"))
    (tmp_path / "progress.cpp").write_text(r'''
#include <cmath>
#include <iostream>
#include <memory>
#include <stdexcept>
#include "rcl/time.h"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "pluginlib/class_loader.hpp"
#include "nav2_core/progress_checker.hpp"

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("controller_server");
  const auto plugin = node->declare_parameter<std::string>("progress_checker.plugin", "");
  pluginlib::ClassLoader<nav2_core::ProgressChecker> loader("nav2_core", "nav2_core::ProgressChecker");
  auto checker = loader.createSharedInstance(plugin);
  auto clock = node->get_clock();
  if (rcl_enable_ros_time_override(clock->get_clock_handle()) != RCL_RET_OK) return 2;
  checker->initialize(node, "progress_checker");
  geometry_msgs::msg::PoseStamped pose;
  auto sample = [&](double seconds, double x, double yaw) {
    if (rcl_set_ros_time_override(clock->get_clock_handle(),
        static_cast<int64_t>(seconds * 1e9)) != RCL_RET_OK) {
      throw std::runtime_error("ROS_CLOCK_OVERRIDE_FAILED");
    }
    pose.pose.position.x = x;
    pose.pose.orientation.z = std::sin(yaw / 2.);
    pose.pose.orientation.w = std::cos(yaw / 2.);
    return checker->check(pose);
  };
  auto angle = [&](double value) {
    const auto result = node->set_parameters_atomically({
      rclcpp::Parameter("progress_checker.required_movement_angle", value)});
    if (!result.successful) throw std::runtime_error(result.reason);
    checker->reset();
  };

  // The active YAML defaults to translation-only coverage progress.
  std::cout << "default " << sample(100., 0., 0.) << ' '
    << sample(107., 0., .06) << ' ' << sample(108.1, 0., .12) << '\n';

  // Use exactly the dynamic value selected by the production packet helper.
  angle(std::stod(argv[1]));
  std::cout << "rotation " << sample(200., 0., 0.) << ' '
    << sample(207., 0., .06) << ' ' << sample(208.1, 0., .06) << ' '
    << sample(215.2, 0., .06) << '\n';
  checker->reset();
  std::cout << "standing " << sample(300., 0., 0.) << ' '
    << sample(307.9, 0., 0.) << ' ' << sample(308.1, 0., 0.) << '\n';
  checker->reset();
  std::cout << "noise " << sample(400., 0., 0.) << ' '
    << sample(407., 0., .02) << ' ' << sample(408.1, 0., .03) << '\n';
  checker->reset();
  std::cout << "translation " << sample(500., 0., 0.) << ' '
    << sample(507., .11, 0.) << ' ' << sample(508.1, .11, 0.) << ' '
    << sample(515.2, .11, 0.) << '\n';

  // Resetting to an EXPLORE packet must restore the original RC guarantee.
  angle(std::stod(argv[2]));
  std::cout << "coverage " << sample(600., 0., 0.) << ' '
    << sample(607., 0., .06) << ' ' << sample(608.1, 0., .12) << '\n';
  checker.reset(); node.reset(); rclcpp::shutdown();
}
''')
    (tmp_path / "CMakeLists.txt").write_text('''
cmake_minimum_required(VERSION 3.16)
project(progress_probe LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 17)
find_package(ament_cmake REQUIRED)
find_package(rcl REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(pluginlib REQUIRED)
find_package(nav2_core REQUIRED)
add_executable(progress progress.cpp)
target_link_directories(progress PRIVATE "@PREFIX@")
ament_target_dependencies(progress rcl rclcpp rclcpp_lifecycle pluginlib nav2_core)
'''.replace("@PREFIX@", str(prefix / "lib")))
    cmake = str(prefix / "bin/cmake")
    build = tmp_path / "build"
    for command in ([cmake, "-S", str(tmp_path), "-B", str(build),
                     "-DCMAKE_C_COMPILER=/usr/bin/gcc", "-DCMAKE_CXX_COMPILER=/usr/bin/g++"],
                    [cmake, "--build", str(build), "--parallel", "1"]):
        result = subprocess.run(command, env=env, capture_output=True, text=True, timeout=120)
        assert result.returncode == 0, result.stderr[-4000:]
    yaw = controller_progress_angle(dict(mode="NAVIGATE", goal=[0., 0., math.radians(10)]))
    coverage = controller_progress_angle(dict(mode="EXPLORE", goal=[1., 0., None]))
    result = subprocess.run([str(build / "progress"), str(yaw), str(coverage), "--ros-args",
        "--params-file", str(ROOT / "conf/nav2_planner.yaml")],
        env=env, capture_output=True, text=True, timeout=15)
    assert result.returncode == 0, result.stderr
    assert dict(line.split(maxsplit=1) for line in result.stdout.splitlines()) == {
        "default": "1 1 0", "rotation": "1 1 1 0", "standing": "1 1 0",
        "noise": "1 1 0", "translation": "1 1 1 0", "coverage": "1 1 0"}
