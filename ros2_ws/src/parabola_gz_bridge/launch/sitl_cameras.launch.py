"""Launch the Gazebo camera bridge and QGC video overlay."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context, *args, **kwargs):
    world = LaunchConfiguration("world").perform(context)
    model = LaunchConfiguration("model").perform(context)
    qgc_host = LaunchConfiguration("qgc_host").perform(context)
    qgc_port = int(LaunchConfiguration("qgc_port").perform(context))
    fps = int(LaunchConfiguration("fps").perform(context))
    bitrate = int(LaunchConfiguration("bitrate_kbps").perform(context))
    dictionary = LaunchConfiguration("aruco_dictionary").perform(context)
    target_id = int(LaunchConfiguration("target_id").perform(context))

    base = f"/world/{world}/model/{model}"
    fpv_image = f"{base}/link/fpv_camera_link/sensor/fpv_camera/image"
    down_image = f"{base}/link/down_camera_link/sensor/down_camera/image"

    bridge = ExecuteProcess(
        cmd=[
            "ros2",
            "run",
            "ros_gz_bridge",
            "parameter_bridge",
            f"{fpv_image}@sensor_msgs/msg/Image[gz.msgs.Image",
            f"{down_image}@sensor_msgs/msg/Image[gz.msgs.Image",
        ],
        output="screen",
        name="parabola_image_bridge",
    )

    vision_video = Node(
        package="parabola_gz_bridge",
        executable="vision_video_node",
        name="parabola_vision_video",
        output="screen",
        parameters=[
            {
                "fpv_topic": fpv_image,
                "down_topic": down_image,
                "qgc_host": qgc_host,
                "qgc_port": qgc_port,
                "fps": fps,
                "bitrate_kbps": bitrate,
                "aruco_dictionary": dictionary,
                "target_id": target_id,
                "enable_qgc_stream": True,
            }
        ],
    )
    return [bridge, vision_video]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("world", default_value="parabola_open_field"),
            DeclareLaunchArgument("model", default_value="rc_cessna_dual_cam_0"),
            DeclareLaunchArgument("qgc_host", default_value="127.0.0.1"),
            DeclareLaunchArgument("qgc_port", default_value="5602"),
            DeclareLaunchArgument("fps", default_value="30"),
            DeclareLaunchArgument("bitrate_kbps", default_value="4000"),
            DeclareLaunchArgument("aruco_dictionary", default_value="DICT_4X4_50"),
            DeclareLaunchArgument("target_id", default_value="0"),
            OpaqueFunction(function=_setup),
        ]
    )
