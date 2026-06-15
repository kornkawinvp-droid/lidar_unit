# (1) Import — นำเข้า Library ที่จำเป็น
import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


# (2) Entry Point — ฟังก์ชันหลักที่ ROS2 เรียกเมื่อใช้ ros2 launch
def generate_launch_description():

    # (3) Body — เตรียม path ไปยังไฟล์ config
    pkg_share = get_package_share_directory('lidar_unit')   # ชื่อ Package

    laser_filter_config_path = os.path.join(
        pkg_share, 'config', 'laser_filter.yaml'             # กฎการกรอง LaserScan
    )

    scan_guard_config = os.path.join(
    get_package_share_directory('lidar_unit'), 'config', 'scan_guard.yaml'
    )

    return LaunchDescription([

        # --- Node ที่ 1: TF Static Transform (base_link -> laser) ---
        # บอกตำแหน่งติดตั้ง LiDAR เทียบฐานหุ่น (yaw 3.14 = หมุน 180 องศา)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_tf_pub_laser',
            output='screen',
            # arguments: x      y    z      yaw    pitch roll  parent       child
            arguments=['0.27', '0', '0.38', '3.14', '0', '0', 'base_link', 'laser'],
        ),

        # --- Node ที่ 2: SLLIDAR C1 Driver ---
        # อ่านข้อมูลดิบจาก LiDAR -> ส่งออก /scan  (C1 baud = 460800)
        Node(
            package='sllidar_ros2',
            executable='sllidar_node',
            name='sllidar_node',
            output='screen',
            parameters=[{
                'channel_type':     'serial',
                'serial_port':      '/dev/rplidar',   # << เปลี่ยนให้ตรงพอร์ต LiDAR
                'serial_baudrate':  460800,
                'frame_id':         'laser',
                'inverted':         False,
                'angle_compensate': True,
                'scan_mode':        'Standard',
            }],
        ),

        # --- Node ที่ 3: Laser Filter ---
        # รับ /scan -> กรองตาม laser_filter.yaml -> ส่งออก /scan_filtered
        Node(
            package='laser_filters',
            executable='scan_to_scan_filter_chain',
            name='laser_filter',
            output='screen',
            parameters=[laser_filter_config_path],
            remappings=[
                ('/scan', '/scan'),                   # Input: สแกนดิบจาก LiDAR
                ('/scan_filtered', '/scan_filtered'), # Output: สแกนที่กรองแล้ว
            ],
        ),

        # --- Node ที่ 4: Scan Guard (LIDAR safety) ---
        # รับ /scan_filtered -> เจอวัตถุโซนหน้า -> สั่งหยุดที่ /cmd_vel_safety
        # forward_offset_deg=180 เพราะ LiDAR ติดหมุน 180 องศา (yaw 3.14)
        Node(
            package='lidar_unit',
            executable='scan_guard',
            output='screen',
            parameters=[scan_guard_config],
        ),
        Node(
            package='rviz2',
            executable='rviz2'
        ),
        Node(
            package='twist_mux',
            executable='twist_mux',
            name='twist_mux',
            output='screen',
            parameters=[
                '/home/kornkawin/ros2_ws/src/lidar_unit/config/priority_twist_mux.yaml',
                {'use_stamped': False},
            ],
            remappings=[('cmd_vel_out', '/cmd_vel_raw')],
        ),

    # (4) Guard — ปิด LaunchDescription
    ])