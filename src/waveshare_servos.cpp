#include "waveshare_servos.hpp"

#include <vector>
#include <algorithm>
#include <cmath>
#include <string>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

namespace waveshare_servos {
    void WaveshareServo::get_state() {
        pos_state_ = static_cast<double>(sm_st->ReadPos(id_)) * 2 * M_PI / steps_ - pos_offset_;
        vel_state_ = static_cast<double>(sm_st->ReadSpeed(id_)) * rotation_ * 2 * M_PI / steps_; // rads/s
        // ReadCurrent(ID) return unitless value, multiply by static current (6mA)
        double current = static_cast<double>(sm_st->ReadCurrent(id_)) * 0.006;
        torq_state_ = current * KT_;
        temp_state_ = static_cast<double>(sm_st->ReadTemper(id_));
    }

    void WaveshareServo::init_pos() {
        double init_pos = static_cast<double>(sm_st->ReadPos(id_)) * 2 * M_PI / steps_ - pos_offset_;
        pos_cmd_ = init_pos;
    }

    hardware_interface::CallbackReturn WaveshareServos::on_init(
        const hardware_interface::HardwareComponentInterfaceParams &params) {
        if (hardware_interface::SystemInterface::on_init(params) !=
            hardware_interface::CallbackReturn::SUCCESS) {
            return hardware_interface::CallbackReturn::ERROR;
        }
        if (info_.hardware_parameters["baud_rate"].length() > 0) {
            baudrate_ = std::stoi(info_.hardware_parameters["baud_rate"]);
        }
        if (info_.hardware_parameters["device_port"].length() > 0) {
            port_ = info_.hardware_parameters["device_port"];
        }

        // check urdf definitions
        all_servos_.resize(info_.joints.size());
        int i = 0;
        for (const hardware_interface::ComponentInfo &joint: info_.joints) {
            all_servos_[i].id_ = std::stoul(joint.parameters.find("id")->second);
            all_servos_[i].sm_st = &sm_st;
            all_servos_[i].steps_ = default_steps_;
            all_servos_[i].max_speed_ = default_max_speed_;
            all_servos_[i].max_acc_ = default_max_acc_;
            all_servos_[i].rotation_ = 1;

            // check num, order, and type of state interfaces
            if (joint.state_interfaces.size() != 4) {
                RCLCPP_FATAL(rclcpp::get_logger("waveshare_servos"),
                    "joint has the wrong number of state interfaces");
                return hardware_interface::CallbackReturn::ERROR;
            }
            if (joint.state_interfaces[0].name != hardware_interface::HW_IF_POSITION) {
                RCLCPP_FATAL(rclcpp::get_logger("waveshare_servos"),
                    "a joint does not have the position state interface first");
                return hardware_interface::CallbackReturn::ERROR;
            }
            if (joint.state_interfaces[1].name != hardware_interface::HW_IF_VELOCITY) {
                RCLCPP_FATAL(rclcpp::get_logger("waveshare_servos"),
                    "a joint does not have the velocity state interface second");
                return hardware_interface::CallbackReturn::ERROR;
            }
            if (joint.state_interfaces[2].name != "torque") {
                RCLCPP_FATAL(rclcpp::get_logger("waveshare_servos"),
                    "a joint does not have the torque state interface third");
                return hardware_interface::CallbackReturn::ERROR;
            }
            if (joint.state_interfaces[3].name != "temperature") {
                RCLCPP_FATAL(rclcpp::get_logger("waveshare_servos"),
                    "a joint does not have the temperature state interface fourth");
                return hardware_interface::CallbackReturn::ERROR;
            }

            // check presence and types of command interfaces
            if (joint.command_interfaces.size() < 1) {
                RCLCPP_FATAL(rclcpp::get_logger("waveshare_servos"),
                    "a joint does not have a command interfaces");
                return hardware_interface::CallbackReturn::ERROR;
            }
            for (long unsigned int ci = 0; ci < joint.command_interfaces.size(); ci++) {
                if (joint.command_interfaces[ci].name != hardware_interface::HW_IF_POSITION &&
                    joint.command_interfaces[ci].name != hardware_interface::HW_IF_VELOCITY) {
                    RCLCPP_FATAL(rclcpp::get_logger("waveshare_servos"),
                        "a joint is using a command interface that isn't position or velocity");
                    return hardware_interface::CallbackReturn::ERROR;
                }
            }

            // store ids in different vectors by type
            if (joint.parameters.find("type")->second == "pos") {
                all_servos_[i].type_ = pos;
            }
            else if (joint.parameters.find("type")->second == "vel") {
                all_servos_[i].type_ = vel;
            }
            else {
                RCLCPP_FATAL(rclcpp::get_logger("waveshare_servos"),
                    "a joint has the wrong type, it should be vel or pos");
                return hardware_interface::CallbackReturn::ERROR;
            }

            // save pose offsets to work around motor movement limitations
            auto offset = joint.parameters.find("offset");
            if (offset != joint.parameters.end()) {
                all_servos_[i].pos_offset_ = std::stod(offset->second);
            }

            auto rotation = joint.parameters.find("rotation");
            if (rotation != joint.parameters.end()) {
                all_servos_[i].rotation_ = std::stoi(rotation->second);
                RCLCPP_WARN(rclcpp::get_logger("waveshare_servos"),
                    "Rotation[%d] -> %d -> %d", i, all_servos_[i].id_, all_servos_[i].rotation_);
            }

            i++;
        }
        return hardware_interface::CallbackReturn::SUCCESS;
    }

    hardware_interface::CallbackReturn WaveshareServos::on_configure(
        const rclcpp_lifecycle::State & /*previous_state*/) {
        // start servo communication
        if (!sm_st.begin(baudrate_, port_.c_str())) {
            return hardware_interface::CallbackReturn::ERROR;
        }
        // ping motors
        for (size_t i = 0; i < all_servos_.size(); i++) {
            if (sm_st.Ping(all_servos_[i].id_) == -1) {
                RCLCPP_WARN(rclcpp::get_logger("waveshare_servos"),
                    "unable to ping motor id '%d'", all_servos_[i].id_);
            }
            else {
                // set motor modes: 0 = servo, 1 = closed loop wheel
                // Shortcut
                sm_st.Mode(all_servos_[i].id_, all_servos_[i].type_);
            }
        }

        return hardware_interface::CallbackReturn::SUCCESS;
    }

    std::vector<hardware_interface::StateInterface> WaveshareServos::export_state_interfaces() {
        std::vector<hardware_interface::StateInterface> state_interfaces;

        for (size_t i = 0; i < all_servos_.size(); i++) {
            state_interfaces.emplace_back(hardware_interface::StateInterface(
                info_.joints[i].name, hardware_interface::HW_IF_POSITION, &all_servos_[i].pos_state_));
            state_interfaces.emplace_back(hardware_interface::StateInterface(
                info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &all_servos_[i].vel_state_));
            state_interfaces.emplace_back(hardware_interface::StateInterface(
                info_.joints[i].name, "torque", &all_servos_[i].torq_state_));
            state_interfaces.emplace_back(hardware_interface::StateInterface(
                info_.joints[i].name, "temperature", &all_servos_[i].temp_state_));
        }

        return state_interfaces;
    }

    std::vector<hardware_interface::CommandInterface> WaveshareServos::export_command_interfaces() {
        std::vector<hardware_interface::CommandInterface> command_interfaces;

        for (size_t i = 0; i < all_servos_.size(); i++) {
            for (size_t ci = 0; ci < info_.joints[i].command_interfaces.size(); ci++) {
                if (info_.joints[i].command_interfaces[ci].name == hardware_interface::HW_IF_POSITION) {
                    command_interfaces.emplace_back(hardware_interface::CommandInterface(
                        info_.joints[i].name, hardware_interface::HW_IF_POSITION, &all_servos_[i].pos_cmd_));
                }
                if (info_.joints[i].command_interfaces[ci].name == hardware_interface::HW_IF_VELOCITY) 
                        {
                    command_interfaces.emplace_back(hardware_interface::CommandInterface(
                        info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &all_servos_[i].vel_cmd_));
                }
            }
        }

        return command_interfaces;
    }

    hardware_interface::CallbackReturn WaveshareServos::on_activate(
        const rclcpp_lifecycle::State & /*previous_state*/) {
        // set position commands to current positions before any movement to not move on start
        for (size_t i = 0; i < all_servos_.size(); i++) {
            all_servos_[i].init_pos();
        }

        return hardware_interface::CallbackReturn::SUCCESS;
    }

    hardware_interface::CallbackReturn WaveshareServos::on_deactivate(
        const rclcpp_lifecycle::State & /*previous_state*/) {
        // set velocities to 0 on close, doesn't work on ctrl-C
        for (size_t i = 0; i < all_servos_.size(); i++) {
            all_servos_[i].vel_cmd_ = 0.0;
        }
        auto now = rclcpp::Clock().now();
        auto period = rclcpp::Duration(0, 0);  // zero duration
        this->write(now, period);

        return hardware_interface::CallbackReturn::SUCCESS;
    }

    hardware_interface::return_type WaveshareServos::read(
        const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/) {
        for (size_t i = 0; i < all_servos_.size(); i++) {
            all_servos_[i].get_state();
        }

        return hardware_interface::return_type::OK;
    }

    hardware_interface::return_type WaveshareServos::write(
        const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/) {
        static u8 *p_ids_pnt_ = NULL;
        static s16* p_pos_ar_ = NULL;
        static u16* p_vel_ar_ = NULL;
        static u8*  p_acc_ar_ = NULL;
        static u8 *v_ids_pnt_ = NULL;
        static s16* v_vel_ar_ = NULL;
        static u8*  v_acc_ar_ = NULL;
        u8 pos_size = 0;
        u8 vel_size = 0;

        if (p_ids_pnt_ == NULL) {
            // Allocate once for the lifetime of this process.
            p_ids_pnt_ = new u8[all_servos_.size()];
            p_pos_ar_ = new s16[all_servos_.size()];
            p_vel_ar_ = new u16[all_servos_.size()];
            p_acc_ar_ = new u8[all_servos_.size()];
            v_ids_pnt_ = new u8[all_servos_.size()];
            v_vel_ar_ = new s16[all_servos_.size()];
            v_acc_ar_ = new u8[all_servos_.size()];
        }

        for (size_t i = 0; i < all_servos_.size(); i++) {
            if (all_servos_[i].type_ == pos) {
                p_ids_pnt_[pos_size] = all_servos_[i].id_;
                double pos = all_servos_[i].pos_cmd_ + all_servos_[i].pos_offset_;
                p_pos_ar_[pos_size] = (pos * all_servos_[i].steps_) / (2 * M_PI);
                p_vel_ar_[pos_size] = (all_servos_[i].vel_cmd_ * all_servos_[i].steps_) / (2 * M_PI);
                p_acc_ar_[pos_size] = all_servos_[i].max_acc_;
                pos_size++;
            }
            else if (all_servos_[i].type_ == vel) {
                v_ids_pnt_[vel_size] = all_servos_[i].id_;
                v_vel_ar_[vel_size] = (all_servos_[i].vel_cmd_ * all_servos_[i].steps_) * all_servos_[i].rotation_ / (2 * M_PI);
                v_acc_ar_[vel_size] = all_servos_[i].max_acc_;
                vel_size++;
            }
        }

        if (pos_size > 0) {
            sm_st.SyncWritePosEx(p_ids_pnt_, pos_size, p_pos_ar_, p_vel_ar_, p_acc_ar_);
        }
        if (vel_size > 0) {
            sm_st.SyncWriteSpe(v_ids_pnt_, vel_size, v_vel_ar_, v_acc_ar_);
        }

        return hardware_interface::return_type::OK;
    }

    hardware_interface::CallbackReturn WaveshareServos::on_cleanup(
        const rclcpp_lifecycle::State & /*previous_state*/) {
        sm_st.end();
        all_servos_.resize(0);

        return hardware_interface::CallbackReturn::SUCCESS;
    }

}  // namespace waveshare_servos

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
        waveshare_servos::WaveshareServos, hardware_interface::SystemInterface)
