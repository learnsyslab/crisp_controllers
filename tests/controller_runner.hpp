#pragma once

#include <chrono>
#include <cstdint>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <hardware_interface/loaned_command_interface.hpp>
#include <hardware_interface/loaned_state_interface.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <rclcpp/rclcpp.hpp>

/**
 * @brief Initialize ROS in a domain of its own, whatever ROS_DOMAIN_ID is set to.
 *
 * The tests publish sensor readings and a robot description, which must never reach a real robot.
 */
inline void init_test_domain(int argc, char ** argv) {
  rclcpp::InitOptions options;
  options.set_domain_id(99);
  rclcpp::init(argc, argv, options);
}

inline const char * const kTestJointNames[] = {"j1", "j2", "j3", "j4", "j5", "j6"};

/** @brief Arm with six revolute joints, a wrist F/T sensor and a tool 0.15 m in front of it. */
inline std::string test_robot_urdf() {
  const char * const offsets[] = {"0 0 0.3", "0 0 0.1", "0 0 0.4", "0 0 0.2", "0 0 0.2", "0 0 0.1"};
  const char * const axes[] = {"0 0 1", "0 1 0", "0 1 0", "0 0 1", "0 1 0", "0 0 1"};

  std::string urdf = "<robot name=\"arm\"><link name=\"base\"/>";
  std::string parent = "base";
  for (size_t i = 0; i < 6; ++i) {
    const std::string joint = kTestJointNames[i];
    const std::string link = "link_" + joint;
    urdf += "<link name=\"" + link +
      "\"><inertial><origin xyz=\"0 0 0.1\"/><mass value=\"1\"/>"
      "<inertia ixx=\"0.01\" iyy=\"0.01\" izz=\"0.01\" ixy=\"0\" ixz=\"0\" iyz=\"0\"/>"
      "</inertial></link>";
    urdf += "<joint name=\"" + joint + "\" type=\"revolute\"><parent link=\"" + parent +
      "\"/><child link=\"" + link + "\"/><origin xyz=\"" + offsets[i] + "\"/><axis xyz=\"" +
      axes[i] + "\"/><limit lower=\"-3\" upper=\"3\" effort=\"100\" velocity=\"3\"/></joint>";
    parent = link;
  }
  urdf += "<link name=\"sensor\"/><joint name=\"sensor_joint\" type=\"fixed\"><parent link=\"" +
    parent +
    "\"/><child link=\"sensor\"/><origin xyz=\"0 0 0.05\"/></joint>"
    "<link name=\"tool\"/><joint name=\"tool_joint\" type=\"fixed\"><parent link=\"sensor\"/>"
    "<child link=\"tool\"/><origin xyz=\"0 0 0.15\"/></joint></robot>";
  return urdf;
}

/**
 * @brief Runs a controller on the test arm without a controller manager.
 *
 * The robot description comes from a stand-in for the robot_state_publisher node, and the joint
 * interfaces are plain memory, so the arm stays where it is put.
 */
template <typename Controller>
class ControllerRunner {
public:
  ControllerRunner(const std::vector<double> & q, std::vector<rclcpp::Parameter> parameters) {
    const std::vector<std::string> joints(std::begin(kTestJointNames), std::end(kTestJointNames));
    parameters.emplace_back("joints", joints);
    parameters.emplace_back("end_effector_frame", "tool");

    node_ = std::make_shared<rclcpp::Node>("robot_state_publisher");
    node_->declare_parameter("robot_description", test_robot_urdf());

    const auto options = rclcpp::NodeOptions()
                           .allow_undeclared_parameters(true)
                           .automatically_declare_parameters_from_overrides(true)
                           .parameter_overrides(parameters);
    if (
      controller_.init("test_controller", test_robot_urdf(), 1000, "", options) !=
      controller_interface::return_type::OK) {
      throw std::runtime_error("init failed");
    }

    // The controller waits for the robot description while it is configured
    spinner_ = std::make_unique<Spinner>();
    spinner_->executor.add_node(node_);
    spinner_->executor.add_node(controller_.get_node()->get_node_base_interface());
    spinner_->thread = std::thread([this]() { spinner_->executor.spin(); });

    check_state(controller_.configure(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

    for (size_t i = 0; i < joints.size(); ++i) {
      states_.push_back(
        make_interface<hardware_interface::StateInterface>(joints[i], "position", q[i]));
    }
    for (const auto & joint : joints) {
      states_.push_back(make_interface<hardware_interface::StateInterface>(joint, "velocity", 0.0));
      commands_.push_back(
        make_interface<hardware_interface::CommandInterface>(joint, "effort", 0.0));
    }
    std::vector<hardware_interface::LoanedStateInterface> loaned_states;
    std::vector<hardware_interface::LoanedCommandInterface> loaned_commands;
    for (const auto & state : states_) {
      loaned_states.emplace_back(state);
    }
    for (const auto & command : commands_) {
      loaned_commands.emplace_back(command, nullptr);
    }
    controller_.assign_interfaces(std::move(loaned_commands), std::move(loaned_states));

    check_state(
      controller_.get_node()->activate(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  }

  ~ControllerRunner() {
    spinner_.reset();
    controller_.release_interfaces();
  }

  /** @brief Run control cycles of 1 ms and return the commanded joint torques. */
  std::vector<double> update(int cycles) {
    for (int i = 0; i < cycles; ++i) {
      const auto result = controller_.update(
        node_->get_clock()->now(), rclcpp::Duration(std::chrono::milliseconds(1)));
      if (result != controller_interface::return_type::OK) {
        throw std::runtime_error("update failed");
      }
    }
    std::vector<double> torques;
    for (const auto & command : commands_) {
      torques.push_back(command->template get_optional<double>().value());
    }
    return torques;
  }

  /** @brief Node to publish to the controller from. */
  rclcpp::Node::SharedPtr node() { return node_; }

private:
  struct Spinner {
    ~Spinner() {
      executor.cancel();
      if (thread.joinable()) {
        thread.join();
      }
    }
    rclcpp::executors::MultiThreadedExecutor executor;
    std::thread thread;
  };

  template <typename Interface>
  static std::shared_ptr<Interface>
  make_interface(const std::string & joint, const std::string & name, double value) {
    hardware_interface::InterfaceInfo info;
    info.name = name;
    info.data_type = "double";
    auto interface =
      std::make_shared<Interface>(hardware_interface::InterfaceDescription(joint, info));
    if (!interface->set_value(value)) {
      throw std::runtime_error("cannot set " + joint + "/" + name);
    }
    return interface;
  }

  static void check_state(const rclcpp_lifecycle::State & state, uint8_t expected) {
    if (state.id() != expected) {
      throw std::runtime_error("unexpected lifecycle state " + state.label());
    }
  }

  Controller controller_;
  rclcpp::Node::SharedPtr node_;
  std::vector<hardware_interface::StateInterface::SharedPtr> states_;
  std::vector<hardware_interface::CommandInterface::SharedPtr> commands_;
  std::unique_ptr<Spinner> spinner_;
};
