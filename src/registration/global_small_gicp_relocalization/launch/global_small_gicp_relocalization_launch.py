# Copyright 2025 Lihan Chen
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # Map fully qualified names to relative ones so the node's namespace can be prepended.
    # In case of the transforms (tf), currently, there doesn't seem to be a better alternative
    # https://github.com/ros/geometry2/issues/32
    # https://github.com/ros/robot_state_publisher/pull/30
    # TODO(orduno) Substitute with `PushNodeRemapping`
    #              https://github.com/ros2/launch_ros/issues/56
    remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]

    node = Node(
        package="global_small_gicp_relocalization",
        executable="global_small_gicp_relocalization_node",
        namespace="",
        output="screen",
        emulate_tty=True,  # 开启提示颜色
        remappings=remappings,
        parameters=[
            {
                "num_threads": 4,
                "num_neighbors": 10,
                "global_leaf_size": 0.25,
                "registered_leaf_size": 0.25,
                "max_dist_sq": 1.0,
                # Coarse-to-fine recovery (runs at startup, on /initialpose, and after a failed fine match)
                "coarse_leaf_size": 0.8,
                "medium_leaf_size": 0.5,
                "coarse_max_dist_sq": 9.0,   # 3.0 m search radius
                "medium_max_dist_sq": 2.25,  # 1.5 m search radius
                "min_inlier_ratio": 0.5,     # accept pose only if >= 50% of scan points match the map
                "map_frame": "map",
                "odom_frame": "odom",
                "base_frame": "base_footprint",
                "lidar_frame": "livox_frame",
                "robot_base_frame": "base_footprint",
                "prior_pcd_file": "/ros2_ws/src/src/me_nav2_bringup/pcd/nav_test_4_27.pcd",
                "input_cloud_topic": "/registered_scan",
            }
        ],
    )

    return LaunchDescription([node])
