#include "robot_hardware/hardware_api.hpp"


using namespace std;
using namespace status_utils;


StatusCode HardwareAPI::init()
{
    vector<StatusCode> statuses = {
        open_port(),
        apply_settings()
    };

    // Return OK if ALL statuses are OK, otherwise return FAILED
    return statuses_OK(statuses) ? StatusCode::OK : StatusCode::FAILED;

} // end of "init()"


StatusCode HardwareAPI::open_port()
{
    StatusCode init_status = m_serial.init_field("product", "STM32 Virtual ComPort");

    if(init_status != StatusCode::OK)
        return init_status;

    m_serial.set_timeout_ms(500);

    return StatusCode::OK;
    
} // end of "open_port()"


StatusCode HardwareAPI::apply_settings()
{
    vector<StatusCode> statuses = {
        invert_left(true, true), // Invert both encoder and driver for left motor
        invert_right(false, false), // Leave right unchanged (there for completeness)
    };

    // Return OK if ALL statuses are OK, otherwise return FAILED
    return statuses_OK(statuses) ? StatusCode::OK : StatusCode::FAILED;

} // end of "apply_settings()"


StatusCode HardwareAPI::invert_left(bool driver, bool encoder)
{
    int invert_code = -1;

    // Only driver
    if(driver && !encoder)
        invert_code = 0;
    // Only encoder
    else if(!driver && encoder)
        invert_code = 1;
    // Both driver and encoder
    else if(driver && encoder)
        invert_code = 2;

    // Don't do anything if the combination is anything else
    if(invert_code == -1)
        return StatusCode::OK;
    
    return m_serial.write_data<int>(96, invert_code, true);

} // end of "invert_left(bool, bool)"


StatusCode HardwareAPI::invert_right(bool driver, bool encoder)
{
    int invert_code = -1;

    // Only driver
    if(driver && !encoder)
        invert_code = 0;
    // Only encoder
    else if(!driver && encoder)
        invert_code = 1;
    // Both driver and encoder
    else if(driver && encoder)
        invert_code = 2;

    // Don't do anything if the combination is anything else
    if(invert_code == -1)
        return StatusCode::OK;
    
    return m_serial.write_data<int>(97, invert_code, true);

} // end of "invert_left(bool, bool)"


status_utils::StatusCode HardwareAPI::set_kP(double kP)
{
    return m_serial.write_data<double>(106, kP, false);

} // end of "set_kP(double)"

status_utils::StatusCode HardwareAPI::set_kI(double kI)
{
    return m_serial.write_data<double>(107, kI, false);

} // end of "set_kI(double)"


status_utils::StatusCode HardwareAPI::set_kD(double kD)
{
    return m_serial.write_data<double>(108, kD, false);

} // end of "set_kD(double)"


status_utils::StatusCode HardwareAPI::set_kV(double kV)
{
    return m_serial.write_data<double>(110, kV, false);

} // end of "set_kV(double)"


status_utils::StatusCode HardwareAPI::set_kF(double kF)
{
    return m_serial.write_data<double>(109, kF, false);

} // end of "set_kF(double)"


status_utils::StatusCode HardwareAPI::set_integral_bound(double bound)
{
    return m_serial.write_data<double>(111, bound, false);

} // end of "set_integral_bound_(double)"


StatusCode HardwareAPI::enable()
{
    return m_serial.write_data<int>(98, 0, true);
     
} // end of "enable()"


StatusCode HardwareAPI::disable()
{
    return m_serial.write_data<int>(98, 1, true);
     
} // end of "enable()"


StatusCode HardwareAPI::stop_motors()
{
    StatusCode left = set_left_command(0);
    StatusCode right = set_right_command(0);

    return statuses_OK({left, right}) ? StatusCode::OK : StatusCode::FAILED;

} // end of "stop_motors()"


StatusCode HardwareAPI::set_left_command(double command)
{
    return m_serial.write_data<double>(100, command);

} // end of "set_left_command(double)"


StatusCode HardwareAPI::set_right_command(double command)
{
    return m_serial.write_data<double>(103, command);

} // end of "set_right_command(double)"


double HardwareAPI::get_left_angle()
{
    auto read = m_serial.request_data<double>(101);

    if(!read.is_OK())
        return 0;

    return read.value;

} // end of "get_left_angle()"


double HardwareAPI::get_right_angle()
{
    auto read = m_serial.request_data<double>(104);

    if(!read.is_OK())
        return 0;

    return read.value;

} // end of "get_right_angle()"


double HardwareAPI::get_left_velocity()
{
    auto read = m_serial.request_data<double>(102);

    if(!read.is_OK())
        return 0;

    return read.value;

} // end of "get_left_velocity()"


double HardwareAPI::get_right_velocity()
{
    auto read = m_serial.request_data<double>(105);

    if(!read.is_OK())
        return 0;

    return read.value;

} // end of "get_right_velocity()"


StatusCode HardwareAPI::send_commands()
{
    StatusCode left = set_left_command(m_left_wheel.command);
    StatusCode right = set_right_command(m_right_wheel.command);

    return statuses_OK({left, right}) ? StatusCode::OK : StatusCode::FAILED;    

} // end of "send_commands()"


StatusCode HardwareAPI::read_states()
{
    // Update left states
    m_left_wheel.position = get_left_angle();
    m_left_wheel.velocity = get_left_velocity();

    // Update right states
    m_right_wheel.position = get_right_angle();
    m_right_wheel.velocity = get_right_velocity();

    return StatusCode::OK;

} // end of "send_commands()"