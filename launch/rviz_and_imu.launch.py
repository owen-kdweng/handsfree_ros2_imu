from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def _make_nodes(context, *args, **kwargs):
    imu_type = LaunchConfiguration('imu_type').perform(context)

    # 你可以之後擴充成 hfi_b9_ros2 / hfi_b6_ros2
    if imu_type not in ('a9', 'b9', 'b6'):
        imu_type = 'a9'

    imu_exec = f'hfi_{imu_type}_ros2'   # 例如 hfi_a9_ros2

    imu_node = Node(
        package='handsfree_ros2_imu',
        executable=imu_exec,
        name='imu',
        output='screen',
        parameters=[{
            'port': LaunchConfiguration('port'),
            'baudrate': LaunchConfiguration('baudrate'),
            'gra_normalization': LaunchConfiguration('gra_normalization'),
        }]
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz',
        output='screen',
        arguments=['-d', PathJoinSubstitution([
            FindPackageShare('handsfree_ros2_imu'),
            'rviz',
            'handsfree_ros2_imu.rviz'
        ])]
    )

    return [imu_node, rviz_node]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'imu_type',
            default_value='a9',
            description='imu_type [a9, b9, b6]'
        ),
        DeclareLaunchArgument(
            'port',
            default_value='/dev/ttyUSB0',
            description='Serial port'
        ),
        DeclareLaunchArgument(
            'baudrate',
            default_value='921600',
            description='Serial baudrate'
        ),
        DeclareLaunchArgument(
            'gra_normalization',
            default_value='True',
            description='For a9: True to normalize acceleration magnitude'
        ),
        OpaqueFunction(function=_make_nodes),
    ])
