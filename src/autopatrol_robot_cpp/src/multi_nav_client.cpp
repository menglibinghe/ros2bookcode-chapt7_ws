#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>                      // ROS2 Action 客户端相关头文件
#include <nav2_msgs/action/navigate_to_pose.hpp>                  // 导航目标动作消息头文件
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>   // 用于发布带协方差的初始位姿消息
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <yaml-cpp/yaml.h>                                      // 用于解析自定义的YAML文件
#include <tf2/LinearMath/Quaternion.h>                          // 用于欧拉角与四元数的转换
#include <tf2_ros/buffer.h>                                     // 用于存储和查询坐标变换
#include <tf2_ros/transform_listener.h> 
#include <tf2/utils.h>                                          // 用于订阅 /tf 和 /tf_static 话题，获取坐标变换。还提供提供 tf2::getYaw()等便捷工具函数，可从四元数中提取偏航角
#include <ament_index_cpp/get_package_share_directory.hpp> 
#include <string>
#include <vector>                                               // 用于存储解析后的路径点
#include <filesystem>                                           // 用于处理文件路径
#include <thread>                                               // 用于线程休眠，比如sleep_for
#include <autopatrol_interfaces/srv/speech_text.hpp>            // 自定义的语音播报服务
#include "cv_bridge/cv_bridge.h"                                // 负责将 ROS 的 sensor_msgs::msg::Image 转换为 OpenCV 的 cv::Mat
#include "opencv2/opencv.hpp"                                   // 用于图像处理和保存
#include <utility>                                              // 用于 std::make_pair(),// 自动推导为 pair<std::string, bool>，然后形成类似列表(内含结构体），存储路径点名称和拍照标志，还有std::pair<std::string, bool>类别


using NavigateToPose = nav2_msgs::action::NavigateToPose;                       // 单点导航目标动作类型
using GoalHandleNavToPose = rclcpp_action::ClientGoalHandle<NavigateToPose>;    // 导航目标动作句柄，用于获取导航结果和状态
using geometry_msgs::msg::PoseWithCovarianceStamped;
using autopatrol_interfaces::srv::SpeechText;

// 这个节点的作用是初始化机器人位姿，订阅机器人在地图中的位姿，并将其记录为路径，发布到自定义的/actual_path话题上，发送路径点信息语音播报请求然后拍照
class MultiNavClient : public rclcpp::Node {
public:
    //声明一个全局向量变量，用于存储解析后的路径点名称和是否拍照标志
    std::vector<std::pair<std::string, bool>> vec_wp_name = {};

    MultiNavClient(std::string name) : Node(name) {
        // 1. 动态获取当前功能包的 share 目录绝对路径
        std::string package_share_dir = ament_index_cpp::get_package_share_directory("autopatrol_robot_cpp");
        
        // 2. 拼接出安装后的.yaml配置文件的绝对路径
        std::filesystem::path default_yaml_path = std::filesystem::path(package_share_dir) / "config" / "waypoints.yaml";

        // 3. 声明导航路径点参数并获取，然后存放在导航路径点waypoints_file_变量里面
        this->declare_parameter<std::string>("waypoints_file", default_yaml_path.string()); // 声明参数，其默认值为安装后的.yaml配置文件的绝对路径
        this->get_parameter("waypoints_file", waypoints_file_);

        RCLCPP_INFO(this->get_logger(), "即将加载路径文件: %s", waypoints_file_.c_str());   //RCLCPP_INFO 这个日志宏要求传入的必须是一个C字符串指针（const char*），而不能直接传入C++的std::string对象，所以需要.c_str()函数

        // 4. 创建单点导航的Action 客户端，服务名为 "navigate_to_pose"，用于发送导航目标。动作客户端生成函数为自由函数必须绑定当前节点对象的指针this，才能在当前节点中使用
        action_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");

        // 5. 创建初始位姿发布者，发布到 /initialpose 话题
        initial_pose_pub_ = this->create_publisher<PoseWithCovarianceStamped>("/initialpose", 10);

        // 6.Buffer()和TransformListener()须配对使用，在后台持续订阅 /tf 和 /tf_static 话题，并不断将接收到的坐标变换数据写入 tf_buffer_
        tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());          // 创建 TF2 缓冲区对象，使用节点的时钟
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);   // 订阅 /tf 和 /tf_static 话题，并将接收到的坐标变换数据写入 tf_buffer_

        // 7. 创建语音播报服务客户端，服务名为 "speak_text_srv"，用于发送语音播报请求
        speaker_client_ = this->create_client<autopatrol_interfaces::srv::SpeechText>("speak_text_srv");  // 创建语音播报服务客户端

        // 8. 声明图像保存路径参数（默认为包目录的images下）,使用参数是为了预留入口便于使用命令行或launch加载方便调整的参数设置，此处设置了参数默认值
        this->declare_parameter("image_save_path", package_share_dir + "/images/");
        image_save_path_ = this->get_parameter("image_save_path").as_string();
        std::filesystem::create_directories(image_save_path_);          // 确保保存目录存在（humble版本默认的C++17的特性）

        // 9. 创建图像订阅者，订阅相机话题/camera_sensor/image_raw
        image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/camera_sensor/image_raw", 10,
            std::bind(&MultiNavClient::image_callback, this, std::placeholders::_1));   // 订阅相机图像话题，并绑定回调函数，_1表示回调函数的第一个参数是订阅到的消息
    }
    
    //获取当前机器人的位姿，AMCL（自适应蒙特卡洛定位）是概率算法，需要“协方差”这样的不确定性数据
    PoseWithCovarianceStamped get_current_pose(){
        PoseWithCovarianceStamped current_pose;
        try {
            // 使用 rclcpp::Time(0) 表示获取最新时间，搭配 rclcpp::Duration 设置超时(超时5s后报错)
            auto transform = tf_buffer_->lookupTransform("map", "base_link", rclcpp::Time(0), rclcpp::Duration::from_seconds(5.0));
            
            current_pose.header.frame_id = "map";
            current_pose.header.stamp = this->now();
            current_pose.pose.pose.position.x = transform.transform.translation.x;
            current_pose.pose.pose.position.y = transform.transform.translation.y;
            current_pose.pose.pose.position.z = transform.transform.translation.z;
            current_pose.pose.pose.orientation = transform.transform.rotation;

        } catch (const tf2::TransformException & ex) {
            RCLCPP_ERROR(this->get_logger(), "获取当前位姿失败: %s", ex.what());
        }
        return current_pose;
    }



    // 自动设置初始位姿的函数(通过发布初始位姿话题/initialpose实现)，效果等同于RViz2 中使用“2D Pose Estimate”工具设置地图上机器人的初始位置和方向，
    //然后初始化TF树，解析YAML文件形成路径点向量，等待导航动作服务端上线
    void setInitialPose(std::vector<geometry_msgs::msg::PoseStamped>& poses,double x, double y, double yaw) {
        //检查订阅初始位姿的节点（AMCL）数目，等待订阅者连接，如无订阅者，则循环等待500ms，避免发布消息却无节点订阅
        while (initial_pose_pub_->get_subscription_count() == 0) {
            RCLCPP_WARN(this->get_logger(), "等待 AMCL 订阅 /initialpose 话题...");
            std::this_thread::sleep_for(std::chrono::milliseconds(500));        // 等待500ms后再次检查订阅者连接数，期间即使有订阅者也要等到周期结束再结束循环
        }

        auto msg = PoseWithCovarianceStamped();
        msg.header.frame_id = "map";            //参考坐标系为地图坐标系
        msg.header.stamp = this->now();

        // 设置位置
        msg.pose.pose.position.x = x;
        msg.pose.pose.position.y = y;
        msg.pose.pose.position.z = 0.0;

        // 设置朝向 (欧拉角转四元数)
        tf2::Quaternion q;
        q.setRPY(0, 0, yaw);                    // 设置欧拉角度，然后转换为四元数
        msg.pose.pose.orientation.x = q.x();
        msg.pose.pose.orientation.y = q.y();
        msg.pose.pose.orientation.z = q.z();
        msg.pose.pose.orientation.w = q.w();

        // 设置协方差矩阵 (表示初始位置的不确定性)，x、y、z、roll、pitch、yaw组成的6x6协方差矩阵
        msg.pose.covariance[0]  = 0.25;   // x方差
        msg.pose.covariance[7]  = 0.25;   // y方差
        msg.pose.covariance[35] = 0.0685; // yaw方差

        initial_pose_pub_->publish(msg);
        RCLCPP_INFO(this->get_logger(), "已自动发布初始位姿: x=%.2f, y=%.2f, yaw=%.2f", x, y, yaw);
        
        // 强制休眠2秒，给AMCL一点时间处理初始位姿并生成粒子云
        std::this_thread::sleep_for(std::chrono::seconds(2)); 
    

        //等待 TF 树就绪 (确保 map -> base_link 的转换可用)
        RCLCPP_INFO(this->get_logger(), "等待 TF 树 (map -> base_link) 建立...");
        try {
            // 使用 rclcpp::Time(0) 表示获取最新时间，搭配 rclcpp::Duration 设置超时
            auto transform = tf_buffer_->lookupTransform("map", "base_link", rclcpp::Time(0), rclcpp::Duration::from_seconds(15.0));
            RCLCPP_INFO(this->get_logger(), "TF 树已就绪！");           // 如果能成功获取到转换，则说明 TF 树已经建立
        } catch (const tf2::TransformException & ex) {
            RCLCPP_ERROR(this->get_logger(), "等待 TF 树超时或失败，请检查 AMCL 和仿真是否正常运行！错误信息: %s", ex.what());
            return;
        }

        //解析 YAML 文件，路径点装入poses向量
        if (!loadWaypointsFromYaml(poses)) {                   //loadWaypointsFromYaml()函数用于解析 YAML 文件，并将路径点存储在 poses 向量中
            RCLCPP_ERROR(this->get_logger(), "读取 YAML 失败，退出导航。");
            return;
        }

        //等待导航动作服务端上线
        if (!action_client_->wait_for_action_server(std::chrono::seconds(10))) {
            RCLCPP_ERROR(this->get_logger(), "无法连接到 Nav2 导航服务器！请确保 Nav2 已启动。");
            return;
        }

        //等待语音服务端上线
        if (speaker_client_->wait_for_service(std::chrono::seconds(10))) {
            RCLCPP_INFO(this->get_logger(), "语音播报服务已连接！");
        } 
        else {
            RCLCPP_ERROR(this->get_logger(), "无法连接到语音播报服务，请确保语音播报节点已启动！");
        }

    }

    // 核心导航逻辑：输入目标点位姿，采用同步方式通过动作请求实现对单个路径目标点pose进行导航
    bool navigateToPose(geometry_msgs::msg::PoseStamped pose) {
        //带重试机制的发送目标路径点
        auto goal_msg = NavigateToPose::Goal();     // 创建导航的目标点消息，封装了创建目标点的位姿的话题信息
        goal_msg.pose = pose;                   

        GoalHandleNavToPose::SharedPtr goal_handle = nullptr;       // 声明导航目标点句柄(初值为空指针)，便于后续获取导航结果请求的结果状态
        int max_retries = 3; // 最多重试 3 次

        for (int i = 0; i < max_retries; ++i) {
            RCLCPP_INFO(this->get_logger(), "尝试发送单点导航目标 (第 %d 次)...", i + 1);

            auto send_goal_future = action_client_->async_send_goal(goal_msg);  // 异步发送导航目标，返回一个 future 对象，包含了等待目标是否被接受

            // 6. 同步等待发送目标的任务即导航目标服务被服务端确认接收到，在等待 send_goal_future 的过程中，
            //节点依然在“心跳”。如果此时有其他话题的消息到达，或者有其他定时器触发，节点依然可以正常处理这些回调。
            if (rclcpp::spin_until_future_complete(this->get_node_base_interface(), send_goal_future) != 
                rclcpp::FutureReturnCode::SUCCESS) {

                RCLCPP_WARN(this->get_logger(), "发送目标超时，准备重试...");
                std::this_thread::sleep_for(std::chrono::seconds(2));
                continue;
            }

            //如果发送目标的任务的请求确认接收到并且目标被服务端接受，则获取目标句柄并跳出重试循环；否则打印警告信息并等待2秒后重试
            goal_handle = send_goal_future.get();       //获取导航目标句柄，存储了导航目标服务的请求的结果状态信息
            if (goal_handle) {
                RCLCPP_INFO(this->get_logger(), "✅ 导航目标已被接受！");
                break; // 成功被接受，跳出重试循环
            } else {
                RCLCPP_WARN(this->get_logger(), "⚠️ 导航目标被服务器拒绝！可能是系统尚未完全稳定，2秒后重试...");
                std::this_thread::sleep_for(std::chrono::seconds(2));
            }
        }

        // 如果重试次数耗尽仍未被接受，则退出
        if (!goal_handle) {
            RCLCPP_ERROR(this->get_logger(), "❌ 导航目标多次被拒绝，退出导航。");
            return 0;
        }

        // 6. 发送获取机器人执行导航动作结果的请求，然后根据返回的结果判断获取导航请求是否被接受
        auto result_future = action_client_->async_get_result(goal_handle);     // 异步发送获取导航动作执行的结果，返回一个future对象，包含了等待请求导航结果的状态信息
        if (rclcpp::spin_until_future_complete(this->get_node_base_interface(), result_future) !=   //同步等待获取导航动作执行的请求结果，直到收到结果或超时
            rclcpp::FutureReturnCode::SUCCESS) {
            RCLCPP_ERROR(this->get_logger(), "获取导航结果失败！");
            return 0;
        }
        // 7. 获取导航动作结果并打印最终状态
        auto wrapped_result = result_future.get();     //获取实际的导航结果，包含了导航动作执行的最终状态和结果信息
        if (wrapped_result.code == rclcpp_action::ResultCode::SUCCEEDED) {
            RCLCPP_INFO(this->get_logger(), "🎉 目标路径点导航成功完成！");
            return 1;
        } 
        else {
            RCLCPP_WARN(this->get_logger(), "导航失败或被取消。");
            return 0;
        }
    }


    // 语音播报函数，调用语音播报节点服务
    int send_speech(const std::string& text) {
        // 创建语音播报服务请求消息
        auto request = std::make_shared<autopatrol_interfaces::srv::SpeechText::Request>();
        request->text = text;

        // 异步调用语音播报服务
        auto future_result = speaker_client_->async_send_request(request);

        // 同步等待语音播报服务响应
        if (rclcpp::spin_until_future_complete(this->get_node_base_interface(), future_result) ==
            rclcpp::FutureReturnCode::SUCCESS) {
            RCLCPP_INFO(this->get_logger(), "语音播报已完成: %s", text.c_str());
            return 1;
        } 
        else {
            RCLCPP_ERROR(this->get_logger(), "语音播报服务调用失败！");
            return 0;
        }
    }

    // 核心功能：记录当前缓存的图像，主程序而非回调函数把最新图像存起来，其他回调函数可以正常被触发执行
    void record_image(std::string point_name) {
        // 创建图像文件时加锁保护，防止回调函数正在写入时主线程读取导致崩溃
        std::lock_guard<std::mutex> lock(image_mutex_);
        
        //如果图像消息不为空
        if (latest_image_ != nullptr) {
            try {
                // 1. 将 ROS 图像消息转换为 OpenCV 格式 (强制转换为 bgr8 彩色图)
                cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(latest_image_, "bgr8");

                // 3. 拼接文件保存的路径
                std::string filename = image_save_path_ + point_name + ".png";
                
                cv::imwrite(filename, cv_ptr->image);
                RCLCPP_INFO(this->get_logger(), "图像已保存至: %s", filename.c_str());
            } 
            catch (cv_bridge::Exception& e) {
                RCLCPP_ERROR(this->get_logger(), "cv_bridge 转换异常: %s", e.what());
            }
        } 
        else {
            RCLCPP_WARN(this->get_logger(), "尚未接收到图像，无法保存！");
        }
    }



private:
    std::string waypoints_file_;
    rclcpp_action::Client<NavigateToPose>::SharedPtr action_client_;            // 导航动作客户端，用于发送导航目标点并获取导航结果
    rclcpp::Publisher<PoseWithCovarianceStamped>::SharedPtr initial_pose_pub_;  // 初始位姿发布者，用于发布机器人在地图上的初始位置和方向
    rclcpp::Client<SpeechText>::SharedPtr speaker_client_;
    
    // TF 相关成员变量
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    // 图像订阅相关成员变量
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;        // 图像订阅者，用于接收相机图像
    sensor_msgs::msg::Image::SharedPtr latest_image_ = nullptr;                 // 缓存最新图像消息
    std::mutex image_mutex_;                                                    // 互斥锁，保证线程安全
    std::string image_save_path_;


    // 解析自定义的YAML参数文件(内容格式为非标准的)的辅助函数，将路径点位姿保存到向量参数内，返回值为是否成功解析
    bool loadWaypointsFromYaml(std::vector<geometry_msgs::msg::PoseStamped>& poses) {
        if (waypoints_file_.empty()) {
            RCLCPP_ERROR(this->get_logger(), "未指定 waypoints_file 参数！");
            return false;
        }

        try {
            YAML::Node yaml_content = YAML::LoadFile(waypoints_file_);    // 加载 YAML 文件
            if (!yaml_content["waypoints"]) {                             // 检查是否存在 "waypoints" 字段
                RCLCPP_ERROR(this->get_logger(), "YAML 中未找到 'waypoints' 字段");
                return false;
            }

            for (const auto& wp : yaml_content["waypoints"]) { 
                vec_wp_name.push_back({wp["name"].as<std::string>("unnamed"),
                       wp["isPhotographed"].as<bool>(false)}); //根据路径点顺序存放路径点名称和拍照标志，若name字段不存在，则使用默认值"unnamed"
                geometry_msgs::msg::PoseStamped pose;
                pose.header.frame_id = "map"; 
                pose.header.stamp = this->now();

                pose.pose.position.x = wp["x"].as<double>();
                pose.pose.position.y = wp["y"].as<double>();
                pose.pose.position.z = 0.0;

                tf2::Quaternion q;
                q.setRPY(0, 0, wp["yaw"].as<double>());
                pose.pose.orientation.x = q.x();
                pose.pose.orientation.y = q.y();
                pose.pose.orientation.z = q.z();
                pose.pose.orientation.w = q.w();

                poses.push_back(pose);
                RCLCPP_INFO(this->get_logger(), "加载航点: %s (x=%.2f, y=%.2f)",    // 打印加载的路径点信息，格式为小数点后两位的浮点数
                            wp["name"].as<std::string>("unnamed").c_str(),         //如果name字段不存在，则使用默认值"unnamed"
                            pose.pose.position.x, pose.pose.position.y);
            }
            return !poses.empty();          // 如果解析成功且路径点不为空，则返回 true，否则返回 false
        } catch (const YAML::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "YAML 解析异常: %s", e.what());
            return false;
        }
    }

    // 图像订阅回调函数：只负责把最新图像存起来，不做耗时操作,否则会阻塞其他回调函数，导致导航动作服务端无法及时响应
    void image_callback(const sensor_msgs::msg::Image::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(image_mutex_);
        latest_image_ = msg; // 更新最新图像，因为latest_image_是共享资源，所以需要加锁保护，防止主线程在保存图像时被回调函数修改导致崩溃
    }

};


int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<MultiNavClient>("Tan_robot");
    
    std::vector<geometry_msgs::msg::PoseStamped> poses;     // 声明vector变量，用于存储解析后的路径点位姿
    node->setInitialPose(poses,0.0, 0.0, 0.0);              //获取路径点向量，设置初始位姿


    //遍历个点循环,开始逐点导航，语音播报路径点名并拍照
    for (unsigned long itr = 0; itr < poses.size(); ++itr) {
        const auto& wp = poses[itr];                        
        //导航到单个点
        node->navigateToPose(wp);

        RCLCPP_INFO(node->get_logger(), "已到达路径点:%s, x=%.2f, y=%.2f, yaw=%.2f", 
            node->vec_wp_name[itr].first.c_str(), 
            wp.pose.position.x, 
            wp.pose.position.y, 
            tf2::getYaw(wp.pose.orientation));
        //播报语音
        char x_[64],y_[64],yaw_[64];                            //字符型数组保存待播报的文本
        snprintf(x_, sizeof(x_), "%.2f", wp.pose.position.x);   //将浮点数转换为字符串，保留两位小数，转换为待播报的文本，保存在字符数组
        snprintf(y_, sizeof(y_), "%.2f", wp.pose.position.y);
        snprintf(yaw_, sizeof(yaw_), "%.2f", tf2::getYaw(wp.pose.orientation));
        std::string speech_txt = "已到达路径点: "+ node->vec_wp_name[itr].first
         + "，坐标为: x=" + x_ + ", y=" + y_ + ", 朝向为: yaw=" + yaw_;
        speech_txt = node->vec_wp_name[itr].second ? speech_txt + ",已拍照" : speech_txt;
        if(node->send_speech(speech_txt) != 1) {
            RCLCPP_ERROR(node->get_logger(), "语音播报失败！");
        }
        //拍照
        if(node->vec_wp_name[itr].second){  //如果拍照标志为true，则拍照        
            node->record_image(node->vec_wp_name[itr].first);
        }
    }

   
    //导航结束，播报并输出结束信息	
    
    rclcpp::shutdown();
    return 0;
}