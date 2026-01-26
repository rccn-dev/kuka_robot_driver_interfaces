/* @author Aytaç Kahveci */
#ifndef KUKA_HARDWARE_INTERFACE_H
#define KUKA_HARDWARE_INTERFACE_H

#include <memory>
#include <string>
#include <vector>

// ROS 2
#include <rclcpp/rclcpp.hpp>

// ros2_control
#include <hardware_interface/hardware_component_interface.hpp>
#include <hardware_interface/hardware_info.hpp>
#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <rclcpp_lifecycle/state.hpp>

// KUKA CrossCommClient
#include <kuka_ros_open_comm/KRLPos.h>
#include <kuka_ros_open_comm/KRLE6Pos.h>
#include <kuka_ros_open_comm/kuka_client.h>

namespace kuka_hw_interface
{
    class KukaHardwareInterface : public hardware_interface::SystemInterface
    {
    public:
        KukaHardwareInterface() = default;

        hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareComponentInterfaceParams &params) override;
        std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
        std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
        hardware_interface::return_type read(const rclcpp::Time &time, const rclcpp::Duration &period) override;
        hardware_interface::return_type write(const rclcpp::Time &time, const rclcpp::Duration &period) override;
        hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &previous_state) override;
        hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &previous_state) override;

    private:
        void configureFromHardwareInfo();
        bool has_position_command_interface(const hardware_interface::ComponentInfo &joint) const;

        std::size_t n_dof_{0};
        std::vector<std::string> joint_names_;

        std::vector<double> pos_;
        std::vector<double> vel_;
        std::vector<double> eff_;
        std::vector<double> cmd_pos_;
        std::vector<double> last_cmd_pos_;

        std::string host_;
        int port_{7000};

        std::unique_ptr<kukaClient> client_;
        std::unique_ptr<KRLPos> pos_act_;
        std::unique_ptr<KRLPos> goal_pos_;

        rclcpp::Logger logger_{rclcpp::get_logger("kuka_hw_cart")};
    };
} // namespace kuka_hw_interface
#endif
