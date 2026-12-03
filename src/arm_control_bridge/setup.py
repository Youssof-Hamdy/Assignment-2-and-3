from setuptools import find_packages, setup

package_name = 'arm_control_bridge'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='youssef',
    maintainer_email='yoyoabouhelwah2006@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'trajectory_pub = arm_control_bridge.trajectory_pub:main',
            'serial_bridge = arm_control_bridge.serial_bridge:main',
            'pick_and_place_server = arm_control_bridge.pick_and_place_server:main',
        ],
    },
)