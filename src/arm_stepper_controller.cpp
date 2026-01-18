#include "arm_stepper_controller/arm_stepper_controller.hpp"
#include <pluginlib/class_list_macros.hpp>
#include <cmath>
#include <algorithm>

namespace arm_stepper_controller
{

hardware_interface::CallbackReturn
ArmStepperController::on_init(const hardware_interface::HardwareInfo & info)
{
  if (SystemInterface::on_init(info) != CallbackReturn::SUCCESS)
    return CallbackReturn::ERROR;

  port_ = info.hardware_parameters.at("port");

  serial_ = std::make_unique<motion_sdk::USBSerial>(port_, 115200);

  if (!serial_->open())
  {
    RCLCPP_ERROR(logger_, "Failed to open serial port");
    return CallbackReturn::ERROR;
  }

  stepper_ = std::make_unique<motion_sdk::Stepper>(*serial_);

  if (!stepper_->ping())
  {
    RCLCPP_ERROR(logger_, "Stepper ping failed");
    return CallbackReturn::ERROR;
  }

  RCLCPP_INFO(logger_, "Arm Stepper hardware initialized");
  return CallbackReturn::SUCCESS;
}


hardware_interface::CallbackReturn
ArmStepperController::on_activate(const rclcpp_lifecycle::State &)
{
  float angle_deg = 0.0f;

  if (stepper_ && stepper_->getPosition(angle_deg))
  {
    double angle_rad = angle_deg * M_PI / 180.0;

    position_state_   = angle_rad;
    position_command_ = angle_rad;

    RCLCPP_INFO(logger_, "Initial position synced: %.2f deg", angle_deg);
  }
  else
  {
    RCLCPP_WARN(logger_, "Failed to read initial stepper position");
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}


std::vector<hardware_interface::StateInterface>
ArmStepperController::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;

  state_interfaces.emplace_back(
    info_.joints[0].name,
    hardware_interface::HW_IF_POSITION,
    &position_state_);

  return state_interfaces;
}


std::vector<hardware_interface::CommandInterface>
ArmStepperController::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;

  command_interfaces.emplace_back(
    info_.joints[0].name,
    hardware_interface::HW_IF_POSITION,
    &position_command_);

  return command_interfaces;
}


hardware_interface::return_type
ArmStepperController::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  float angle_deg = 0.0f;

  if (stepper_ && stepper_->getPosition(angle_deg))
  {
    position_state_ = angle_deg * M_PI / 180.0;
  }

  return hardware_interface::return_type::OK;
}


hardware_interface::return_type
ArmStepperController::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (stepper_)
  {
    position_command_ = std::clamp(position_command_, 5.0, 355.0);

    double cmd_deg = position_command_ * 180.0 / M_PI;

    stepper_->setPosition(static_cast<float>(cmd_deg));
  }

  return hardware_interface::return_type::OK;
}

}  // namespace arm_stepper_controller


PLUGINLIB_EXPORT_CLASS(
  arm_stepper_controller::ArmStepperController,
  hardware_interface::SystemInterface
)
