#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/path.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <cmath>

class PathRecorderPub : public rclcpp::Node {
public:
    PathRecorderPub() : Node("path_recorder") {
        path_.header.frame_id = "map";
        pub_ = this->create_publisher<nav_msgs::msg::Path>("/actual_path", 10);

        tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(200),
            std::bind(&PathRecorderPub::on_timer_callback, this));
    }

private:
    void on_timer_callback() {
        if (!tf_buffer_->canTransform("map", "base_link", tf2::TimePointZero)) {
            return;
        }
        auto tf = tf_buffer_->lookupTransform("map", "base_link", tf2::TimePointZero);

        geometry_msgs::msg::PoseStamped pose;
        pose.header.frame_id = "map";
        pose.header.stamp = this->now();
        pose.pose.position.x = tf.transform.translation.x;
        pose.pose.position.y = tf.transform.translation.y;
        pose.pose.position.z = tf.transform.translation.z;
        pose.pose.orientation = tf.transform.rotation;

        if (!path_.poses.empty()) {
            const auto& last = path_.poses.back().pose.position;
            double dist = std::hypot(pose.pose.position.x - last.x, pose.pose.position.y - last.y);
            if (dist < 0.05) {
                pub_->publish(path_);
                return;
            }
        }

        path_.header.stamp = this->now();
        path_.poses.push_back(pose);
        pub_->publish(path_);
    }

    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_;
    nav_msgs::msg::Path path_;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PathRecorderPub>());
    rclcpp::shutdown();
    return 0;
}