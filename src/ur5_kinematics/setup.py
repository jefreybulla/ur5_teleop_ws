from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'ur5_kinematics'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jb',
    maintainer_email='jefrey.bulla@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'forward_kinematics_demo = ur5_kinematics.forward_kinematics_demo:main',
            'joint_state_demo = ur5_kinematics.joint_state_demo:main',
            'resolved_rates_demo = ur5_kinematics.resolved_rates_demo:main',
            'joint_state_idle = ur5_kinematics.joint_state_idle:main',
            'joint_goal_smoke_test = ur5_kinematics.joint_goal_smoke_test:main',
        ],
    },
)
