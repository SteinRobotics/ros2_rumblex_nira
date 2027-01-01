from setuptools import setup
import os, glob

package_name = 'nira_teleop'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],

    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob.glob('launch/*.py')),
        ('share/nira_teleop/config/nira', ['config/nira/controllers.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Christian Stein',
    maintainer_email='stein.robotics@gmail.com',
    description='Teleoperation (joystick, remote control) for the Nira hexapod',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'node_teleop = nira_teleop.node_teleop:main',
            'node_teleop_simulated = nira_teleop.node_teleop_simulated:main',
        ],
    },
)
