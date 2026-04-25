from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'modbus_interface'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # ✅ Installs your launch files
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        # ✅ Installs your images so the GUI can find them
        (os.path.join('share', package_name), glob('*.png')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='npd',
    maintainer_email='sonamaha0517@gmail.com',
    description='AMR Control Interface with Daly BMS Integration',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'modbus_node = modbus_interface.modbus_node:main',
            'joystick_lidar_control = modbus_interface.joystick_lidar_control:main',
            'gui_app = modbus_interface.gui_app:main',
            'car_visualizer = modbus_interface.car_visualizer:main',
            'signal_lamp = modbus_interface.signal_lamp:main',
            # ✅ Added battery_node entry point
            'battery_node = modbus_interface.battery_node:main',
        ],
    },
)