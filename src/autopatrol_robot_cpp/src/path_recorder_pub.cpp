#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/path.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <cmath>

// 这个节点的作用是订阅机器人在地图中的位姿，并将其记录为路径，发布到自定义的/actual_path话题上，然后在Rviz添加/actual_path话题即可看到机器人在地图中的轨迹
class PathRecorderPub : public rclcpp::Node {
public:
    PathRecorderPub() : Node("path_recorder") {
        path_.header.frame_id = "map";
        pub_ = this->create_publisher<nav_msgs::msg::Path>("/actual_path", 10);

        tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);   //创建 TF2 的缓存区和监听器。监听器会自动订阅系统中的 TF 话题，并将坐标变换数据存入缓存区中。

        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(200),
            std::bind(&PathRecorderPub::on_timer_callback, this));
    }

private:
    // nav_msgs::msg::Path包含消息头std_msgs::msg::Header header（包含时间戳和坐标系ID）
    //以及std::vector<geometry_msgs::msg::PoseStamped> poses（位姿点向量）
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_;
    nav_msgs::msg::Path path_;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;        // tf2_ros::Buffer用于存储tf变换信息
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;   // tf2_ros::TransformListener用于监听tf变换信息，并将其存储到tf_buffer_中
    rclcpp::TimerBase::SharedPtr timer_;


    void on_timer_callback() {
        //检查 TF 缓存中是否存在从 "map" 坐标系到 "base_link"（机器人底盘中心）坐标系的变换。tf2::TimePointZero 表示获取最新可用的变换
        if (!tf_buffer_->canTransform("map", "base_link", tf2::TimePointZero)) {   
            return;
        }
        auto tf = tf_buffer_->lookupTransform("map", "base_link", tf2::TimePointZero);
        
        geometry_msgs::msg::PoseStamped pose;       // 创建一个位姿点消息类对象，用于存储机器人当前在地图中的位姿
        pose.header.frame_id = "map"; 
        pose.header.stamp = this->now();
        pose.pose.position.x = tf.transform.translation.x;
        pose.pose.position.y = tf.transform.translation.y;
        pose.pose.position.z = tf.transform.translation.z;
        pose.pose.orientation = tf.transform.rotation;

        // 如果路径中已经有位姿点，则计算当前位姿与路径中最后一个位姿的欧几里得距离
        if (!path_.poses.empty()) {
            const auto& last = path_.poses.back().pose.position;    //获取整条路径的位姿向量内最后一个元素的坐标位置，直接取地址
            double dist = std::hypot(pose.pose.position.x - last.x, pose.pose.position.y - last.y); //计算当前位姿与路径中最后一个位姿的欧几里得距离
            if (dist < 0.05) {          //如果距离小于0.05米，则认为机器人没有明显移动，不需要更新路径(防止冗余数据)，直接返回
                pub_->publish(path_);
                return;
            }
        }
        
        // 更新路径消息的时间戳，并将当前位姿点添加到路径中，然后发布更新后的路径消息
        path_.header.stamp = this->now();
        path_.poses.push_back(pose);
        pub_->publish(path_);
    }


};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PathRecorderPub>());
    rclcpp::shutdown();
    return 0;
}