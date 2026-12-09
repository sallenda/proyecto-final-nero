import os
from glob import glob

from setuptools import find_packages, setup

"""Set up the ai_vision ROS 2 package."""

package_name = 'ai_vision'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'models'), glob('models/*')),
        (
            os.path.join('share', package_name, 'launch'),
            glob(os.path.join('launch', '*.launch.py')),
        ),
    ],
    install_requires=['setuptools', 'ultralytics'],
    zip_safe=True,
    maintainer='mikson16',
    maintainer_email='jquimi@uc.cl',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'web_cam_node = ai_vision.web_cam_node:main',
            'real_sense_node = ai_vision.real_sense_node:main',
            'yolo_node = ai_vision.yolo_node:main',
            'geometry_node = ai_vision.geometry_node:main',
        ],
    },
)
