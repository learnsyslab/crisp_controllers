#include <vector>

#include <gtest/gtest.h>

#include <crisp_controllers/cartesian_admittance_controller.hpp>
#include <crisp_controllers/cartesian_controller.hpp>

#include "controller_runner.hpp"

template <typename Controller>
class JointLimitRepulsionTest : public testing::Test {
protected:
  /** @brief Torques at the target pose with the first joint 0.05 rad in front of its limit. */
  std::vector<double> torques(bool enabled) {
    ControllerRunner<Controller> runner(
      {2.95, 0.5, 0.8, -0.4, 0.6, 0.2},
      {
        {"joint_limit_repulsion.enabled", enabled},
        {"joint_limit_repulsion.safe_range", 0.1},
        {"joint_limit_repulsion.max_torque", 5.0},
        {"limit_torques", false},
        {"filter.output_torque", 1.0},
      });
    return runner.update(1);
  }
};

using Controllers = testing::
  Types<crisp_controllers::CartesianController, crisp_controllers::CartesianAdmittanceController>;
TYPED_TEST_SUITE(JointLimitRepulsionTest, Controllers);

TYPED_TEST(JointLimitRepulsionTest, PushesAwayFromTheLimitIfEnabled) {
  EXPECT_NEAR(this->torques(true)[0], -2.5, 1e-6);
}

TYPED_TEST(JointLimitRepulsionTest, IsOffIfDisabled) {
  EXPECT_NEAR(this->torques(false)[0], 0.0, 1e-6);
}

int main(int argc, char ** argv) {
  testing::InitGoogleTest(&argc, argv);
  init_test_domain(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
