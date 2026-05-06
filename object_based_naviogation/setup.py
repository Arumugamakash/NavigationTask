import os
from glob import glob
from setuptools import setup

package_name = 'object_based_naviogation'

data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ]


def package_files(data_files, directory_list):

    paths_dict = {}

    for directory in directory_list:
        
        for (path, directories, filenames) in os.walk(directory):

            for filename in filenames:

                file_path = os.path.join(path, filename)
                install_path = os.path.join('share', package_name, path)
                
                if install_path in paths_dict.keys():
                    paths_dict[install_path].append(file_path)
                    
                else:
                    paths_dict[install_path] = [file_path]
                
    for key in paths_dict.keys():
        data_files.append((key, paths_dict[key]))

    return data_files


setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=package_files(data_files, ['launch/', 'worlds/','urdf/','meshes/','models/','config/']),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ros',
    maintainer_email='ros@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={  
        'console_scripts': [
            # 'navigation = object_based_naviogation.simple_docking:main',
            # 'Apriltag_detection = object_based_naviogation.apriltag_detection_node:main',
            # 'Convert_global_frame = object_based_naviogation.object_mapping_node:main',
            # 'Stored_memory = object_based_naviogation.stored_memory:main',
            # 'semantic_command = object_based_naviogation.semantic_command_node:main',
            # 'Navigating_goal = object_based_naviogation.navigating_goal:main',
            # 'Exploration = object_based_naviogation.exploration:main',
            # 'Exploration_goal = object_based_naviogation.explore_and_semantic_goal:main',
            # 'semantic_goal =object_based_naviogation.semantic_goal_to_explore:main',
            # 'semantic_goal1 =object_based_naviogation.semantic_goal_explore_node1:main',
            # 'semantic_goal2 =object_based_naviogation.explore1:main',
            # 'detection =object_based_naviogation.new_apriltag:main',
            # 'goal =object_based_naviogation.new_semantic_goal:main',

            'semantic_command =object_based_naviogation.semantic_goal_command:main',
            'Exploration_goal =object_based_naviogation.semantic_goal_explore:main',
            'Apriltag_detections =object_based_naviogation.apriltag_detection:main',
            'goal2 =object_based_naviogation.explore1:main',

        ],
    },
)   