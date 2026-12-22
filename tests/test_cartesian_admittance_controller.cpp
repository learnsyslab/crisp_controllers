#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include <geometry_msgs/msg/wrench_stamped.hpp>

#include <crisp_controllers/cartesian_admittance_controller.hpp>

#include "controller_runner.hpp"

using crisp_controllers::CartesianAdmittanceController;

namespace {

constexpr char kFtSensorTopic[] = "test_ft_sensor_wrench";

/** @brief Joint torques after the admittance state has settled under a constant F/T reading. */
std::vector<double> settled_torques(
  const std::string & ft_sensor_frame, const geometry_msgs::msg::WrenchStamped & wrench) {
  ControllerRunner<CartesianAdmittanceController> runner(
    {0.3, 0.5, 0.8, -0.4, 0.6, 0.2},
    {
      {"ft_sensor.frame", ft_sensor_frame},
      {"ft_sensor.topic", kFtSensorTopic},
      {"limit_error", false},
      {"limit_torques", false},
      {"filter.output_torque", 1.0},
    });
  auto publisher =
    runner.node()->create_publisher<geometry_msgs::msg::WrenchStamped>(kFtSensorTopic, 1);

  // The arm starts at its target: the torques are zero until the controller gets the wrench.
  const auto is_zero = [](const std::vector<double> & torques) {
    return std::all_of(
      torques.begin(), torques.end(), [](double tau) { return std::abs(tau) < 1e-6; });
  };
  for (int i = 0; i < 5000 && is_zero(runner.update(1)); ++i) {
    publisher->publish(wrench);
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }

  return runner.update(10000);
}

}  // namespace

// The same contact, a force of 10 N at the tool, read by a sensor at the tool and by a sensor
// 0.15 m behind it. The arm has to react in the same way.
TEST(CartesianAdmittanceControllerTest, ResponseDoesNotDependOnSensorPlacement) {
  geometry_msgs::msg::WrenchStamped at_tool;
  at_tool.wrench.force.x = 10.0;

  geometry_msgs::msg::WrenchStamped at_sensor;
  at_sensor.wrench.force.x = 10.0;
  at_sensor.wrench.torque.y = 0.15 * 10.0;  // (0, 0, 0.15) x (10, 0, 0)

  const auto expected = settled_torques("tool", at_tool);
  const auto actual = settled_torques("sensor", at_sensor);

  ASSERT_GT(*std::max_element(expected.begin(), expected.end()), 1.0);
  ASSERT_EQ(actual.size(), expected.size());
  for (size_t i = 0; i < expected.size(); ++i) {
    EXPECT_NEAR(actual[i], expected[i], 1e-4) << "joint " << i + 1;
  }
}

int main(int argc, char ** argv) {
  testing::InitGoogleTest(&argc, argv);
  init_test_domain(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
