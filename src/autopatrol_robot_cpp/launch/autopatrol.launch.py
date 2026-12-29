import os           # 用于处理文件路径
import launch       # ROS2 启动系统
import launch_ros   # ROS2 启动系统的扩展，用于启动 ROS2 节点
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource     # 用于加载 Python 启动文件


def generate_launch_description():
    # 获取与拼接默认路径，已经被节点程序内置了
    pkg_share_dir = get_package_share_directory(
        'autopatrol_robot_cpp')
    patrol_config_path = os.path.join(
        pkg_share_dir, 'config', 'waypoints.yaml')

    # 创建multi_nav_client节点, 并传入参数use_sim_time=True
    action_node_navigation_client= launch_ros.actions.Node(
        package='autopatrol_robot_cpp',
        executable='multi_nav_client',
        parameters=[{'use_sim_time': True}]
    )

    # 创建speakerServer节点
    action_node_speaker_server= launch_ros.actions.Node(
        package='autopatrol_robot_cpp',
        executable='speakerServer',
    )
    
    # 创建PathRecorderPub节点
    action_path_recorder_pub= launch_ros.actions.Node(
        package='autopatrol_robot_cpp',
        executable='path_recorder_pub',
        parameters=[{'use_sim_time': True}]
    )

    return launch.LaunchDescription([
            action_node_navigation_client,
            action_node_speaker_server,
            action_path_recorder_pub
    ])