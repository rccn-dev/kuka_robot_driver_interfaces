/* @author Aytaç Kahveci */
#include <kuka_hw_axis/kuka_hardware_interface.h>

#include <cmath>
#include <pluginlib/class_list_macros.hpp>

namespace
{
constexpr double kRadToDeg = 180.0 / M_PI;
constexpr double kDegToRad = M_PI / 180.0;
}  // namespace

namespace kuka_hw_interface
{
    hardware_interface::CallbackReturn KukaHardwareInterface::on_init(
        const hardware_interface::HardwareComponentInterfaceParams &params)
    {
        if (hardware_interface::SystemInterface::on_init(params) != hardware_interface::CallbackReturn::SUCCESS)
        {
            return hardware_interface::CallbackReturn::ERROR;
        }

        configureFromHardwareInfo();

        if (n_dof_ == 0)
        {
            RCLCPP_ERROR(logger_, "No joints provided in hardware info");
            return hardware_interface::CallbackReturn::ERROR;
        }

        pos_.assign(n_dof_, 0.0);
        vel_.assign(n_dof_, 0.0);
        eff_.assign(n_dof_, 0.0);
        cmd_pos_.assign(n_dof_, 0.0);
        last_cmd_pos_.assign(n_dof_, 0.0);

        return hardware_interface::CallbackReturn::SUCCESS;
    }

    std::vector<hardware_interface::StateInterface> KukaHardwareInterface::export_state_interfaces()
    {
        std::vector<hardware_interface::StateInterface> state_interfaces;
        for (std::size_t i = 0; i < n_dof_; ++i)
        {
            for (const auto &state_interface : info_.joints[i].state_interfaces)
            {
                if (state_interface.name == hardware_interface::HW_IF_POSITION)
                {
                    state_interfaces.emplace_back(joint_names_[i], state_interface.name, &pos_[i]);
                }
                else if (state_interface.name == hardware_interface::HW_IF_VELOCITY)
                {
                    state_interfaces.emplace_back(joint_names_[i], state_interface.name, &vel_[i]);
                }
                else if (state_interface.name == hardware_interface::HW_IF_EFFORT)
                {
                    state_interfaces.emplace_back(joint_names_[i], state_interface.name, &eff_[i]);
                }
                else
                {
                    RCLCPP_WARN(logger_, "Unsupported state interface '%s' for joint '%s'", state_interface.name.c_str(), joint_names_[i].c_str());
                }
            }
        }
        return state_interfaces;
    }

    std::vector<hardware_interface::CommandInterface> KukaHardwareInterface::export_command_interfaces()
    {
        std::vector<hardware_interface::CommandInterface> command_interfaces;
        for (std::size_t i = 0; i < n_dof_; ++i)
        {
            for (const auto &command_interface : info_.joints[i].command_interfaces)
            {
                if (command_interface.name == hardware_interface::HW_IF_POSITION)
                {
                    command_interfaces.emplace_back(joint_names_[i], command_interface.name, &cmd_pos_[i]);
                }
                else
                {
                    RCLCPP_WARN(logger_, "Unsupported command interface '%s' for joint '%s'", command_interface.name.c_str(), joint_names_[i].c_str());
                }
            }
        }
        return command_interfaces;
    }

    hardware_interface::CallbackReturn KukaHardwareInterface::on_activate(const rclcpp_lifecycle::State &)
    {
        client_ = std::make_unique<kukaClient>(host_, port_);
        if (!client_->isConnected())
        {
            RCLCPP_WARN(logger_, "KukaVarProxy server unavailable; running in offline mode");
        }

        axis_act_ = std::make_unique<KRLE6Axis>("$AXIS_ACT", std::vector<std::string>{"A1", "A2", "A3", "A4", "A5", "A6", "E1", "E2", "E3", "E4", "E5", "E6"});
        goal_axis_ = std::make_unique<KRLE6Axis>("kvpGoalE6Axis", std::vector<std::string>{"A1", "A2", "A3", "A4", "A5", "A6", "E1", "E2", "E3", "E4", "E5", "E6"});

        return hardware_interface::CallbackReturn::SUCCESS;
    }

    hardware_interface::CallbackReturn KukaHardwareInterface::on_deactivate(const rclcpp_lifecycle::State &)
    {
        client_.reset();
        axis_act_.reset();
        goal_axis_.reset();
        return hardware_interface::CallbackReturn::SUCCESS;
    }

    hardware_interface::return_type KukaHardwareInterface::read(const rclcpp::Time &, const rclcpp::Duration &)
    {
        if (!client_ || !client_->isConnected() || !axis_act_)
        {
            return hardware_interface::return_type::OK;
        }

        client_->readVariable<KRLE6Axis>(axis_act_.get());
        const auto axis_values = axis_act_->asArray();
        for (std::size_t i = 0; i < n_dof_; i++)
        {
            if (i == 0)
            {
                pos_[i] = axis_values[6] / 1000.0;
            }
            else
            {
                pos_[i] = axis_values[i - 1] * kDegToRad;
            }
        }
        return hardware_interface::return_type::OK;
    }

    hardware_interface::return_type KukaHardwareInterface::write(const rclcpp::Time &, const rclcpp::Duration &)
    {
        if (!client_ || !client_->isConnected() || !goal_axis_)
        {
            return hardware_interface::return_type::OK;
        }

        bool changed = false;
        for (std::size_t i = 0; i < n_dof_; i++)
        {
            if (last_cmd_pos_[i] != cmd_pos_[i])
            {
                last_cmd_pos_[i] = cmd_pos_[i];
                changed = true;
            }
        }

        if (!changed)
        {
            return hardware_interface::return_type::OK;
        }

        goal_axis_->setE1(cmd_pos_[0] * 1000.0);
        goal_axis_->setA1ToA6({
            cmd_pos_[1] * kRadToDeg,
            cmd_pos_[2] * kRadToDeg,
            cmd_pos_[3] * kRadToDeg,
            cmd_pos_[4] * kRadToDeg,
            cmd_pos_[5] * kRadToDeg,
            cmd_pos_[6] * kRadToDeg});

        client_->writeVariable<KRLE6Axis>(goal_axis_.get());
        return hardware_interface::return_type::OK;
    }

    void KukaHardwareInterface::configureFromHardwareInfo()
    {
        n_dof_ = info_.joints.size();
        if (n_dof_ != 7)
        {
            RCLCPP_WARN(logger_, "Expected 7 joints (E1 + A1..A6) but got %zu", n_dof_);
        }
        joint_names_.clear();
        joint_names_.reserve(n_dof_);
        for (const auto &joint : info_.joints)
        {
            joint_names_.push_back(joint.name);
            if (!has_position_command_interface(joint))
            {
                RCLCPP_WARN(logger_, "Joint '%s' does not declare a position command interface", joint.name.c_str());
            }
        }

        const auto ip_it = info_.hardware_parameters.find("robot_ip");
        if (ip_it != info_.hardware_parameters.end())
        {
            host_ = ip_it->second;
        }
        else
        {
            host_ = "127.0.0.1";
            RCLCPP_WARN(logger_, "Missing hardware parameter 'robot_ip'; defaulting to %s", host_.c_str());
        }

        const auto port_it = info_.hardware_parameters.find("robot_port");
        if (port_it != info_.hardware_parameters.end())
        {
            port_ = std::stoi(port_it->second);
        }
        else
        {
            port_ = 7000;
            RCLCPP_WARN(logger_, "Missing hardware parameter 'robot_port'; defaulting to %d", port_);
        }
    }

    bool KukaHardwareInterface::has_position_command_interface(const hardware_interface::ComponentInfo &joint) const
    {
        for (const auto &command_interface : joint.command_interfaces)
        {
            if (command_interface.name == hardware_interface::HW_IF_POSITION)
            {
                return true;
            }
        }
        return false;
    }
}

PLUGINLIB_EXPORT_CLASS(kuka_hw_interface::KukaHardwareInterface, hardware_interface::SystemInterface)
