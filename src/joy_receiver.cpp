#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

using namespace std::chrono_literals;
using std::placeholders::_1;

class JoyReceiver : public rclcpp::Node {
public:
    JoyReceiver()
        : Node("joy_receiver_node") {

        init_parameters();

        cmd_vel_publisher_ = this->create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic_,
            rclcpp::QoS(rclcpp::QoSInitialization::from_rmw(rmw_qos_profile_system_default)));

        joint_trajectory_publisher_ = this->create_publisher<trajectory_msgs::msg::JointTrajectory>(joint_trajectory_topic_,
            rclcpp::QoS(rclcpp::QoSInitialization::from_rmw(rmw_qos_profile_system_default)));

        joy_subscriber_ = this->create_subscription<sensor_msgs::msg::Joy>(
            joy_topic_,
            rclcpp::QoS(rclcpp::QoSInitialization::from_rmw(rmw_qos_profile_system_default)),
            std::bind(&JoyReceiver::joy_callback, this, _1));

        joint_states_subscriber_ = this->create_subscription<sensor_msgs::msg::JointState>(
            joint_states_topic_,
            rclcpp::QoS(rclcpp::QoSInitialization::from_rmw(rmw_qos_profile_system_default)),
            std::bind(&JoyReceiver::joint_states_callback, this, _1));


        cmd_vel_timer_ = this->create_wall_timer(
            std::chrono::duration<double, std::milli>(1000.0 / cmd_vel_publish_rate_hz_),
            std::bind(&JoyReceiver::cmd_vel_publish_callback, this));

        joint_trajectory_timer_ = this->create_wall_timer(
            std::chrono::duration<double, std::milli>(1000.0 / joint_trajectory_publish_rate_hz_),
            std::bind(&JoyReceiver::joint_trajectory_publish_callback, this));

        if (cmd_vel_output_enabled_) {
            joint_trajectory_timer_->cancel();
            RCLCPP_INFO(this->get_logger(), "Enabling cmd_vel output.");
        } else {
            cmd_vel_timer_->cancel();
            RCLCPP_INFO(this->get_logger(), "Enabling joint trajectory output.");
        }
    }

private:
    rclcpp::TimerBase::SharedPtr cmd_vel_timer_;
    rclcpp::TimerBase::SharedPtr joint_trajectory_timer_;

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_publisher_;
    rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr joint_trajectory_publisher_;

    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_subscriber_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_states_subscriber_;

    sensor_msgs::msg::Joy joy_received_ {};
    sensor_msgs::msg::JointState joint_states_received_ {};
    sensor_msgs::msg::JointState joint_states_internal_ {};
    trajectory_msgs::msg::JointTrajectoryPoint prev_point_ {};

    std::string cmd_vel_topic_ { "/cmd_vel" };
    std::string joint_states_topic_ { "/manipulator/joint_states" };
    std::string joint_trajectory_topic_ { "/manipulator/joint_trajectory" };
    std::string joy_topic_ { "/joy" };
    std::string joint_trajectory_link_ { "base_link" };
    std::vector<std::string> joint_names_ { "joint_1", "joint_2", "joint_3", "gripper_1", "gripper_2", "gripper_3" };

    // Global Keybinds 
    int64_t mode_switch_button_ { 2 };

    // Mobility Keybinds
    int64_t linear_x_axis_ { 1 };
    int64_t angular_z_axis_ { 0 };

    int64_t throttle_axis_ { 5 };

    int64_t turbo_enable_button_ { 5 };
    int64_t joy_enable_button_ { 4 };

    // Manipulator Keybinds
    int64_t joint_1_axis_ { 1 };
    int64_t joint_2_axis_ { 0 };
    int64_t joint_3_axis_ { 4 };

    int64_t gripper_close_axis_ { 5 };
    int64_t gripper_open_axis_ { 2 };
    int64_t gripper_rotate_right_button_ { 5 };
    int64_t gripper_rotate_left_button_ { 4 };

    int64_t joints_gain_increase_axis_ { 7 };

    // Mobility Parameters
    double maximum_linear_x_velocity_ { 2.0 };
    double maximum_angular_z_velocity_ { 2.0 };

    double cmd_vel_publish_rate_hz_ { 50.0 };

    // Manipulator Parameters

    double joint_gain_ { M_PI / 50.0 };
    double joint_gain_limit_ { M_PI / 10.0 };
    double joint_gain_change_per_seconds_ { M_PI / 50.0 };

    bool joints_have_acceleration_limits_ { true };
    std::vector<double> joint_accelerations_limits_ { M_PI / 10.0, M_PI / 10.0, M_PI / 10.0 };

    double joint_trajectory_publish_rate_hz_ { 50.0 };

    // Global Parameters
    double joy_axis_deadzone_ { 0.1 };
    double joy_timeout_seconds_ { 0.5 };
    bool cmd_vel_output_enabled_ { true };

    rclcpp::Time prev_joy_received_time_ { this->get_clock()->now() };
    rclcpp::Time prev_joint_states_received_time_ { this->get_clock()->now() };

    void publish_zero_cmd_vel() {
        geometry_msgs::msg::Twist zero_twist;
        zero_twist.linear.x = 0.0;
        zero_twist.angular.z = 0.0;
        cmd_vel_publisher_->publish(zero_twist);
    }

    void publish_zero_joint_trajectory() {
        trajectory_msgs::msg::JointTrajectory zero_traj;
        zero_traj.header.stamp = this->get_clock()->now();
        zero_traj.header.frame_id = joint_trajectory_link_;
        zero_traj.joint_names = joint_names_;

        trajectory_msgs::msg::JointTrajectoryPoint zero_point;
        zero_point.velocities.resize(joint_names_.size(), 0.0);
        if (joints_have_acceleration_limits_) {
            zero_point.accelerations = joint_accelerations_limits_;
        } else {
            zero_point.accelerations.resize(joint_names_.size(), 0.0);
        }
        zero_traj.points.push_back(zero_point);

        joint_trajectory_publisher_->publish(zero_traj);
    }

    void cmd_vel_publish_callback() {
        geometry_msgs::msg::Twist cmd_vel {};

        if (joy_received_.axes.empty() || joy_received_.buttons.empty()) {
            return;
        }

        check_switch_mode_pressed();
        if ((this->get_clock()->now() - prev_joy_received_time_).seconds() < joy_timeout_seconds_) {

            try {

                if (joy_received_.buttons.at(joy_enable_button_)) {

                    double throttle = -(joy_received_.axes.at(throttle_axis_) - 1.0) / 2.0;
                    if (throttle < joy_axis_deadzone_ / 2.0) {
                        throttle = 0.0;
                    }

                    double max_linear_x = maximum_linear_x_velocity_;
                    double max_angular_z = maximum_angular_z_velocity_;

                    if (!joy_received_.buttons[turbo_enable_button_]) {
                        max_linear_x /= 2.0;
                        max_angular_z /= 2.0;
                    }

                    double axis_magnitude = sqrt(
                        joy_received_.axes.at(linear_x_axis_) * joy_received_.axes.at(linear_x_axis_) +
                        joy_received_.axes.at(angular_z_axis_) * joy_received_.axes.at(angular_z_axis_)
                    );
                    double linear_x_axis_magnitude = joy_received_.axes.at(linear_x_axis_);
                    if (fabs(linear_x_axis_magnitude) < joy_axis_deadzone_) {
                        linear_x_axis_magnitude = 0.0;
                    }
                    double angular_z_axis_magnitude = joy_received_.axes.at(angular_z_axis_);
                    if (fabs(angular_z_axis_magnitude) < joy_axis_deadzone_) {
                        angular_z_axis_magnitude = 0.0;
                    }

                    double linear_axis_normalized = 0.0;
                    double angular_axis_normalized = 0.0;
                    if (axis_magnitude < 1e-6) {
                        linear_axis_normalized = 0.0;
                        angular_axis_normalized = 0.0;
                    } else {
                        linear_axis_normalized = linear_x_axis_magnitude / axis_magnitude;
                        angular_axis_normalized = angular_z_axis_magnitude / axis_magnitude;
                    }

                    double linear_x_velocity = linear_axis_normalized * max_linear_x * throttle;
                    double angular_z_velocity = angular_axis_normalized * max_angular_z * throttle;

                    cmd_vel.linear.x = linear_x_velocity;
                    cmd_vel.angular.z = angular_z_velocity;

                }
                cmd_vel_publisher_->publish(cmd_vel);

            } catch (std::out_of_range& err) {
                RCLCPP_ERROR(this->get_logger(), "The axis or button does not exist!\n");
            }
        }
    }

    // Mobility: true,
    // Manipulator: false
    void switch_mode(bool mode) {
        if (mode) {
            if (cmd_vel_timer_->is_canceled()) {
                RCLCPP_INFO(this->get_logger(), "Enabling cmd_vel output.");
                cmd_vel_timer_->reset();
                joint_trajectory_timer_->cancel();
                cmd_vel_output_enabled_ = true;
            }
        } else {
            if (joint_trajectory_timer_->is_canceled()) {
                RCLCPP_INFO(this->get_logger(), "Enabling joint trajectory output.");
                joint_trajectory_timer_->reset();
                cmd_vel_timer_->cancel();
                cmd_vel_output_enabled_ = false;
            }
        }
    }

    bool mode_switch_pressed_ = false;
    void check_switch_mode_pressed() {
        try {
            if (joy_received_.buttons.at(mode_switch_button_)) {
                if (!mode_switch_pressed_) {
                    switch_mode(!cmd_vel_output_enabled_);
                }
                mode_switch_pressed_ = true;
            } else {
                mode_switch_pressed_ = false;
            }
        } catch (std::out_of_range& err) {
            RCLCPP_ERROR(this->get_logger(), "The axis or button does not exist!\n");
        }
    }

    void joint_trajectory_publish_callback() {
        trajectory_msgs::msg::JointTrajectory joint_trajectory {};

        auto current_time = this->get_clock()->now();


        if (joy_received_.axes.empty() || joy_received_.buttons.empty()) {
            return;
        }

        check_switch_mode_pressed();

        if ((current_time - prev_joy_received_time_).seconds() < joy_timeout_seconds_) {

            try {

                sensor_msgs::msg::JointState state { joint_states_received_ };
                if (state.velocity.empty()) {
                    state.velocity.resize(joint_names_.size(), 0.0);
                    state.name = joint_names_;
                    state.header.frame_id = joint_trajectory_link_;
                } else {
                    joint_trajectory.header.frame_id = state.header.frame_id;
                }
                joint_trajectory.header.stamp = current_time;

                joint_trajectory.joint_names = state.name;
                trajectory_msgs::msg::JointTrajectoryPoint point {};

                // Calculate gain
                double gain_change = joy_received_.axes.at(joints_gain_increase_axis_) * joint_gain_change_per_seconds_ / joint_trajectory_publish_rate_hz_;

                joint_gain_ = std::clamp(joint_gain_ + gain_change, 0.0, joint_gain_limit_);

                // Calculate stepper joint trajectories
                double joint_1_mag = joy_received_.axes.at(joint_1_axis_);
                if (fabs(joint_1_mag) < joy_axis_deadzone_) {
                    joint_1_mag = 0.0f;
                }
                double joint_2_mag = joy_received_.axes.at(joint_2_axis_);
                if (fabs(joint_2_mag) < joy_axis_deadzone_) {
                    joint_2_mag = 0.0f;
                }
                double joint_3_mag = joy_received_.axes.at(joint_3_axis_);
                if (fabs(joint_3_mag) < joy_axis_deadzone_) {
                    joint_3_mag = 0.0f;
                }

                if (prev_point_.velocities.empty()) {
                    prev_point_.velocities.resize(3, 0.0);
                }

                state.velocity.at(0) = joint_1_mag * joint_gain_;
                state.velocity.at(1) = joint_2_mag * joint_gain_;
                state.velocity.at(2) = joint_3_mag * joint_gain_;

                for (size_t i = 0; i < 3; i++) {
                    point.velocities.push_back(state.velocity.at(i));
                    if (joints_have_acceleration_limits_) {
                        point.accelerations.push_back(joint_accelerations_limits_.at(i));
                    }
                }

                // Calculate gripper dutycycles
                bool gripper_rotate_right_pressed = static_cast<bool>(joy_received_.buttons.at(gripper_rotate_right_button_));
                bool gripper_rotate_left_pressed = static_cast<bool>(joy_received_.buttons.at(gripper_rotate_left_button_));

                double gripper_close_axis_magnitude = -(joy_received_.axes.at(gripper_close_axis_) - 1.0) / 2.0;
                if (fabs(gripper_close_axis_magnitude) < joy_axis_deadzone_) {
                    gripper_close_axis_magnitude = 0.0f;
                }
                double gripper_open_axis_magnitude = -(joy_received_.axes.at(gripper_open_axis_) - 1.0) / 2.0;
                if (fabs(gripper_open_axis_magnitude) < joy_axis_deadzone_) {
                    gripper_open_axis_magnitude = 0.0f;
                }

                std::vector<double> gripper_duties { 0, 0, 0 };
                if (gripper_rotate_left_pressed && gripper_rotate_right_pressed) {
                    if (gripper_close_axis_magnitude > gripper_open_axis_magnitude) {
                        gripper_duties[0] = 100.0 * gripper_close_axis_magnitude;
                        gripper_duties[1] = 100.0 * gripper_close_axis_magnitude;
                    } else {
                        gripper_duties[0] = -100.0 * gripper_open_axis_magnitude;
                        gripper_duties[1] = -100.0 * gripper_open_axis_magnitude;
                    }
                } else if (gripper_rotate_left_pressed) {
                    gripper_duties[0] = 100.0 * gripper_open_axis_magnitude;
                    gripper_duties[1] = -100.0 * gripper_open_axis_magnitude;
                } else if (gripper_rotate_right_pressed) {
                    gripper_duties[0] = -100.0 * gripper_close_axis_magnitude;
                    gripper_duties[1] = 100.0 * gripper_close_axis_magnitude;

                } else {
                    if (gripper_close_axis_magnitude > gripper_open_axis_magnitude) {
                        gripper_duties[2] = 100.0 * gripper_close_axis_magnitude;
                    } else {
                        gripper_duties[2] = -100.0 * gripper_open_axis_magnitude;
                    }
                }

                for (size_t i = 0; i < gripper_duties.size(); i++) {
                    point.velocities.push_back(gripper_duties.at(i));
                }

                joint_states_internal_ = state;
                joint_trajectory.points.push_back(point);
                prev_point_ = point;

            } catch (std::out_of_range& err) {
                RCLCPP_ERROR(this->get_logger(), "The axis or button does not exist!\n");
            }
        }
        joint_trajectory_publisher_->publish(joint_trajectory);
    }

    void joy_callback(const sensor_msgs::msg::Joy::SharedPtr msg) {
        if (msg != nullptr) {
            prev_joy_received_time_ = this->get_clock()->now();
            joy_received_ = *msg;
        }
    }

    bool joint_state_msg_received_ = false;
    void joint_states_callback(const sensor_msgs::msg::JointState::SharedPtr msg) {
        if (msg != nullptr) {
            prev_joint_states_received_time_ = this->get_clock()->now();
            if (!joint_state_msg_received_) {
                joint_states_internal_ = *msg;
                joint_state_msg_received_ = true;
            }
            joint_states_received_ = *msg;
        }
    }

    void init_parameters() {

        joy_topic_ = this->declare_parameter("joy_topic", joy_topic_);
        cmd_vel_topic_ = this->declare_parameter("cmd_vel_topic", cmd_vel_topic_);
        joint_states_topic_ = this->declare_parameter("joint_states_topic", joint_states_topic_);
        joint_trajectory_topic_ = this->declare_parameter("joint_trajectory_topic", joint_trajectory_topic_);

        linear_x_axis_ = this->declare_parameter("linear_x_joy_axis", linear_x_axis_);
        angular_z_axis_ = this->declare_parameter("angular_z_joy_axis", angular_z_axis_);

        mode_switch_button_ = this->declare_parameter("mode_switch_button", mode_switch_button_);

        throttle_axis_ = this->declare_parameter("throttle_joy_axis", throttle_axis_);

        turbo_enable_button_ = this->declare_parameter("turbo_enable_button", turbo_enable_button_);
        joy_enable_button_ = this->declare_parameter("joy_enable_button", joy_enable_button_);

        joint_1_axis_ = this->declare_parameter("joint_1_axis", joint_1_axis_);
        joint_2_axis_ = this->declare_parameter("joint_2_axis", joint_2_axis_);
        joint_3_axis_ = this->declare_parameter("joint_3_axis", joint_3_axis_);

        gripper_close_axis_ = this->declare_parameter("gripper_close_axis", gripper_close_axis_);
        gripper_open_axis_ = this->declare_parameter("gripper_open_axis", gripper_open_axis_);
        gripper_rotate_right_button_ = this->declare_parameter("gripper_rotate_right_button", gripper_rotate_right_button_);
        gripper_rotate_left_button_ = this->declare_parameter("gripper_rotate_left_button", gripper_rotate_left_button_);

        joints_gain_increase_axis_ = this->declare_parameter("joints_gain_increase_axis", joints_gain_increase_axis_);

        maximum_linear_x_velocity_ = this->declare_parameter("maximum_linear_x_velocity", maximum_linear_x_velocity_);
        maximum_angular_z_velocity_ = this->declare_parameter("maximum_angular_z_velocity", maximum_angular_z_velocity_);

        joint_gain_limit_ = this->declare_parameter("joint_gain_limit", joint_gain_limit_);

        joints_have_acceleration_limits_ = this->declare_parameter("joints_have_acceleration_limits", joints_have_acceleration_limits_);
        joint_accelerations_limits_ = this->declare_parameter("joint_acceleration_limits", joint_accelerations_limits_);

        cmd_vel_publish_rate_hz_ = this->declare_parameter("cmd_vel_publish_rate", cmd_vel_publish_rate_hz_);
        joint_trajectory_publish_rate_hz_ = this->declare_parameter("joint_trajectory_publish_rate", joint_trajectory_publish_rate_hz_);

        joy_timeout_seconds_ = this->declare_parameter("joy_timeout", joy_timeout_seconds_);
    }

};

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<JoyReceiver>());
    rclcpp::shutdown();
    return 0;
}