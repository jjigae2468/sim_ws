from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg_share = get_package_share_directory('hybrid_controller_cpp')
    params_file = os.path.join(pkg_share, 'config', 'controller_params.yaml')

    hybrid_controller = Node(
        package='hybrid_controller_cpp',
        executable='hybrid_controller_node',
        name='hybrid_controller',
        output='screen',
        parameters=[params_file],
        remappings=[
            # 시뮬레이터/실차에 맞게 조절
            ('/car_state/state', '/ego_racecar/odom'),
            ('/local_plan', '/plan'),           # 처음엔 global plan을 local처럼 써도 OK
            ('/drive', '/drive_hybrid')        # MPPI와 충돌 피하려면 이렇게
        ]
    )

    return LaunchDescription([
        hybrid_controller
    ])