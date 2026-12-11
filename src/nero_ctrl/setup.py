import os
from glob import glob

from setuptools import setup


package_name = 'nero_ctrl'

# Modelo MuJoCo que usan ik_node / interceptor_node (via /model_path de main_node):
# src/models_for_simulation/agilex_nero -> share/nero_ctrl/models/agilex_nero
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
	install_requires=['setuptools', 'python-can'],
	zip_safe=True,
	entry_points={
		'console_scripts': [
			'can_module = nero_ctrl.can_module:main',
            'main_node = nero_ctrl.main_node:main',
            'controller_node = nero_ctrl.controller_node:main',
			'ik_node = nero_ctrl.IK_node:main',
			'calibration_node = nero_ctrl.calibration_module:main',
			'parte1_demo = nero_ctrl.parte1_demo:main',
			'interceptor_node = nero_ctrl.interceptor_node:main',
			'depth_sensor = nero_ctrl.depth_sensor_node:main',
			'cube_from_distance = nero_ctrl.cube_from_distance_node:main',
			'cbf_control_node = nero_ctrl.cbf_control_node:main',
			'piramide_node = nero_ctrl.piramide_node:main',
		],
	},
)
