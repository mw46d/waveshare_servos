#ifndef WAVESHARE_SERVOS_HPP_
#define WAVESHARE_SERVOS_HPP_

#include <vector>
#include <string>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "visibility_controls.h"
#include "SCServo.h"

namespace waveshare_servos {
    typedef enum {
        pos = 0,
        vel
    } waveshare_types;

    class WaveshareServo {
    public:
        void get_state();
        void init_pos();

        // command interface variables
        double pos_cmd_;
        double vel_cmd_;
        // state interface variables
        double pos_state_;
        double vel_state_;
        double torq_state_;
        double temp_state_;
        // vector for position offsets
        double pos_offset_;

        SMS_STS *sm_st;
        s32 steps_;
        waveshare_types type_;
        u16 max_speed_;
        u8 id_;
        u8 max_acc_;
        s8 rotation_;

    private:
        double KT_ = 9.0; // torque constant (kg*cm / A)
    };

    class WaveshareServos: public hardware_interface::SystemInterface {
    public:
        RCLCPP_SHARED_PTR_DEFINITIONS(WaveshareServos)

        WAVESHARE_SERVOS_PUBLIC hardware_interface::CallbackReturn on_init(
            const hardware_interface::HardwareComponentInterfaceParams &params) override;

        WAVESHARE_SERVOS_PUBLIC hardware_interface::CallbackReturn on_configure(
            const rclcpp_lifecycle::State &previous_state) override;

        WAVESHARE_SERVOS_PUBLIC std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

        WAVESHARE_SERVOS_PUBLIC std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

        WAVESHARE_SERVOS_PUBLIC hardware_interface::CallbackReturn on_activate(
            const rclcpp_lifecycle::State &previous_state) override;

        WAVESHARE_SERVOS_PUBLIC hardware_interface::CallbackReturn on_deactivate(
            const rclcpp_lifecycle::State &previous_state) override;

        WAVESHARE_SERVOS_PUBLIC hardware_interface::return_type read(
            const rclcpp::Time &time, const rclcpp::Duration &period) override;

        WAVESHARE_SERVOS_PUBLIC hardware_interface::return_type write(
            const rclcpp::Time &time, const rclcpp::Duration &period) override;

        WAVESHARE_SERVOS_PUBLIC hardware_interface::CallbackReturn on_cleanup(
            const rclcpp_lifecycle::State &previous_state) override;

    private:
        void write_pos();
        void write_vel();

        // motor variables
        int baudrate_ = 1000000;
        std::string port_ = "/dev/ttyACM0"; // /dev/ttyTHS1 if using UART
        SMS_STS sm_st;
        int default_steps_ = 4096;
        u16 default_max_speed_ = 6000;
        u8 default_max_acc_ = 150;

        // id group variables
        std::vector<WaveshareServo> all_servos_;
    };
} // namespace waveshare_servos

#endif // WAVESHARE_SERVOS_HPP_
