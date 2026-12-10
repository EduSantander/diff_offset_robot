from glob import glob
from setuptools import find_packages, setup

package_name = 'kinematics_controller'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/mobile_manipulator.yaml']),
        ('share/' + package_name + '/config/benchmark', glob('config/benchmark/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='edu',
    maintainer_email='eduisant@espol.edu.ec',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'kinematics_node = kinematics_controller.kinematics_node:main',
            'teleop_node = kinematics_controller.custom_teleop:main',
            'wheel_logger = loggers.wheel_sysid_logger:main',
            'nav2_eval = loggers.nav2_eval:main',
            'analyze_nav2 = loggers.analyze_nav2_results:main',
            'platform_orientation_controller = kinematics_controller.platform_orientation_controller:main',
            'whole_body_controller = kinematics_controller.whole_body_controller:main',
            'ee_goal = kinematics_controller.ee_goal_cli:main',
            'benchmark = kinematics_controller.benchmark:main',
        ],
    },
)
