#ifndef HARDWARE_API_HPP
#define HARDWARE_API_HPP


#include <memory>
#include <string>
#include <vector>

#include "CommiFaceLib/protocols/serial.hpp"


struct WheelHandle
{
    double command = 0;

    double position = 0;
    double velocity = 0;

}; // struct WheelHandle


class HardwareAPI
{

    public:

        WheelHandle m_left_wheel;
        WheelHandle m_right_wheel;

        status_utils::StatusCode init();

        status_utils::StatusCode open_port();
        status_utils::StatusCode apply_settings();

        status_utils::StatusCode invert_left(bool driver, bool encoder);
        status_utils::StatusCode invert_right(bool driver, bool encoder);

        status_utils::StatusCode set_kP(double kP);
        status_utils::StatusCode set_kI(double kI);
        status_utils::StatusCode set_kD(double kP);
        status_utils::StatusCode set_kV(double kI);
        status_utils::StatusCode set_kF(double kP);
        status_utils::StatusCode set_integral_bound(double bound);

        status_utils::StatusCode enable();
        status_utils::StatusCode disable();

        status_utils::StatusCode stop_motors();

        status_utils::StatusCode set_left_command(double command);
        status_utils::StatusCode set_right_command(double command);

        double get_left_angle();
        double get_left_velocity();

        double get_right_angle();
        double get_right_velocity();

        status_utils::StatusCode send_commands();
        status_utils::StatusCode read_states();

    private:

        SerialInterface m_serial;


}; // class HardwareAPI


#endif // HARDWARE_API_HPP