"""
# Copyright (c) 2024-2026 Rawan Mohamed Elsayed and Murilo Marques Marinho
#
#    This file is part of sas_robot_driver_brov2.
#
#    sas_robot_driver_brov2 is free software: you can redistribute it and/or modify
#    it under the terms of the GNU Lesser General Public License as published by
#    the Free Software Foundation, either version 2.1 of the License, or
#    (at your option) any later version.
#
#    sas_robot_driver_brov2 is distributed in the hope that it will be useful,
#    but WITHOUT ANY WARRANTY; without even the implied warranty of
#    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
#    GNU Lesser General Public License for more details.
#
#    You should have received a copy of the GNU Lesser General Public License
#    along with sas_robot_driver_brov2.  If not, see <https://www.gnu.org/licenses/>.
#
# #######################################################################################
#
#   Author: Rawan M. Elsayed, email: rawan.elsayed@manchester.ac.uk
#   Co-author: Murilo M. Marinho, email: murilomarinho@ieee.org
#
# #######################################################################################
"""

"""
Run this script in a different terminal window or tab. Be ready to close this,
as this activates the real robot if the connection is successful.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config_file = LaunchConfiguration('config_file')

    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file',
            default_value=os.path.join(get_package_share_directory('sas_robot_driver_brov2'), 'config', 'config.yaml')
        ),
        DeclareLaunchArgument(
            'name',
            default_value='brov2_heavy_1',
            description='The name of the node, which selects its parameters in config_file. '
                        'The simulated vehicle has other parameters: brov2_heavy_sim_1'
        ),

        Node(
            package='sas_robot_driver_brov2',
            executable='sas_robot_driver_brov2_node',
            output='screen',
            emulate_tty=True,
            name=LaunchConfiguration('name'),
            parameters=[config_file]
        )
    ])
