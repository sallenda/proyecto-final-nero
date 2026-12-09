import os
from glob import glob

from setuptools import setup

package_name = 'ros2_to_mujoco_nero'

# Modelo MuJoCo publicado en /model_path por main_node:
# src/models_for_simulation/agilex_nero -> share/ros2_to_mujoco_nero/models/agilex_nero
MODELS_SRC = os.path.join('..', 'models_for_simulation')


def model_data_files():
    files = []
    for root, _dirs, names in os.walk(os.path.join(MODELS_SRC, 'agilex_nero')):
        if names:
            dest = os.path.join('share', package_name, 'models', os.path.relpath(root, MODELS_SRC))
            files.append((dest, [os.path.join(root, n) for n in sorted(names)]))
    return files

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        (
            'share/' + package_name,
            ['package.xml'],
        ),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py'),
        ),
        *model_data_files(),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'mujoco_node = ros2_to_mujoco_nero.mujoco_node:main',
            'main_node = ros2_to_mujoco_nero.main_node:main',
            'inverse_kinematics_node = ros2_to_mujoco_nero.inverse_kinematics_node:main',
            'inverse_kinematics_body_jacobian_node = ros2_to_mujoco_nero.inverse_kinematics_body_jacobian_node:main',
            'generator_node = ros2_to_mujoco_nero.generator_node:main',
        ],
    },
)
