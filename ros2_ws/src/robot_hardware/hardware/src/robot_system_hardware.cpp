#include "robot_hardware/robot_system_hardware.hpp"

#include <chrono>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <vector>

#include "hardware_interface/lexical_casts.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"


using namespace status_utils;
using namespace robot_hardware;
using namespace hardware_interface;
using namespace std;


CallbackReturn RobotSystemHardware::on_init(const HardwareComponentInterfaceParams& params)
{

    if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS)
        return CallbackReturn::ERROR;

    if(m_hardware.init() != StatusCode::OK)
    {
        RCLCPP_ERROR(rclcpp::get_logger("RobotSystemHardware"), "Failed to initialize serial port to MCU!");

        return CallbackReturn::FAILURE;
    }

    try
    {
        // Try to apply PID settings
        vector<StatusCode> statuses = {
            m_hardware.set_kP(std::stod(info_.hardware_parameters["kP"])),
            m_hardware.set_kI(std::stod(info_.hardware_parameters["kI"])),
            m_hardware.set_kD(std::stod(info_.hardware_parameters["kD"])),
            m_hardware.set_kV(std::stod(info_.hardware_parameters["kV"])),
            m_hardware.set_kF(std::stod(info_.hardware_parameters["kF"])),
            m_hardware.set_integral_bound(std::stod(info_.hardware_parameters["integral_bound"]))
        };

        // If any are not OK, then return failure
        if(!statuses_OK(statuses))
        {
            RCLCPP_ERROR(rclcpp::get_logger("RobotSystemHardware"), "Failed to configure PID!");

            return CallbackReturn::FAILURE;
        }
    }
    // Catch exceptions
    catch(const exception& e)
    {
        RCLCPP_ERROR(rclcpp::get_logger("RobotSystemHardware"), e.what());
        return CallbackReturn::FAILURE;
    }
    
    return CallbackReturn::SUCCESS;

} // end of "on_init(const HardwareComponentInterfaceParams&)"


vector<StateInterface> RobotSystemHardware::export_state_interfaces()
{
    vector<StateInterface> state_interfaces;

    state_interfaces.emplace_back(StateInterface("left_wheel_joint", HW_IF_POSITION, &m_hardware.m_left_wheel.position));
    state_interfaces.emplace_back(StateInterface("right_wheel_joint", HW_IF_POSITION, &m_hardware.m_right_wheel.position));

    state_interfaces.emplace_back(StateInterface("left_wheel_joint", HW_IF_VELOCITY, &m_hardware.m_left_wheel.velocity));
    state_interfaces.emplace_back(StateInterface("right_wheel_joint", HW_IF_VELOCITY, &m_hardware.m_right_wheel.velocity));

    return state_interfaces;

} // end of "export_state_interfaces()"


vector<CommandInterface> RobotSystemHardware::export_command_interfaces()
{
    vector<CommandInterface> command_interfaces;

    command_interfaces.emplace_back(CommandInterface("left_wheel_joint", HW_IF_VELOCITY, &m_hardware.m_left_wheel.command));
    command_interfaces.emplace_back(CommandInterface("right_wheel_joint", HW_IF_VELOCITY, &m_hardware.m_right_wheel.command));

    return command_interfaces;

} // end of "export_command_interfaces()"


CallbackReturn RobotSystemHardware::on_activate(const rclcpp_lifecycle::State & /*previous_state*/)
{
    RCLCPP_INFO(rclcpp::get_logger("RobotSystemHardware"), "Activating ...please wait...");
    
    if(m_hardware.enable() != StatusCode::OK)
    {
        RCLCPP_ERROR(rclcpp::get_logger("RobotSystemHardware"), "Failed to enable device!");

        return CallbackReturn::FAILURE;
    }
    
    RCLCPP_INFO(rclcpp::get_logger("RobotSystemHardware"), "Successfully activated!");

    return CallbackReturn::SUCCESS;

} // end of "on_actiate(const rclcpp_lifecycle::State&)"


CallbackReturn RobotSystemHardware::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/)
{
    RCLCPP_INFO(rclcpp::get_logger("RobotSystemHardware"), "Deactivating ...please wait...");

    if(m_hardware.disable() != StatusCode::OK)
    {
        RCLCPP_ERROR(rclcpp::get_logger("RobotSystemHardware"), "Failed to disable device!");

        return CallbackReturn::FAILURE;
    }

    RCLCPP_INFO(rclcpp::get_logger("RobotSystemHardware"), "Successfully deactivated!");

    return CallbackReturn::SUCCESS;

} // end of "on_deactiate(const rclcpp_lifecycle::State&)"


return_type RobotSystemHardware::read(const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
    if(m_hardware.read_states() != StatusCode::OK)
    {
        RCLCPP_ERROR(rclcpp::get_logger("RobotSystemHardware"), "Failed to read states from MCU!");

        return return_type::ERROR;
    }

    return return_type::OK;

} // end of "read(const rclcpp::Time&, const rclcpp::Duration&)"


return_type RobotSystemHardware::write(const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
    if(m_hardware.send_commands() != StatusCode::OK)
    {
        RCLCPP_ERROR(rclcpp::get_logger("RobotSystemHardware"), "Failed to write commands to MCU!");

        return return_type::ERROR;
    }

    return return_type::OK;

} // end of "write(const rclcpp::Time&, const rclcpp::Duration&)"


// Export this as a plugin
#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(robot_hardware::RobotSystemHardware, hardware_interface::SystemInterface)
