from setuptools import setup

name = 'nira_teleop_android'
setup(
    name=name, version='0.1.0', packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    description='Android Bluetooth bridge for Nira',
    maintainer='Christian Stein', maintainer_email='stein.robotics@gmail.com',
    license='MIT',
    entry_points={'console_scripts': ['bridge = nira_teleop_android.bridge:main']},
)
