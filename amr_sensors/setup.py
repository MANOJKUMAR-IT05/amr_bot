from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'amr_sensors'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        # Index so ROS 2 can find your package
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        # Install package.xml
        ('share/' + package_name, ['package.xml']),
        # Install all launch files
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=[
        'setuptools',
        'opencv-python',
        'cv_bridge',   # ensure installed via apt: ros-humble-cv-bridge
    ],
    zip_safe=True,
    maintainer='npd',
    maintainer_email='sonamaha0517@gmail.com',
    description='Sensor nodes for AMR project (camera, lidar, person detection)',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'usb_camera_test = amr_sensors.usb_camera_test:main',
            'stereo_splitter = amr_sensors.stereo_splitter:main',
            'front_lidar_reader = amr_sensors.front_lidar_reader:main',
            'person_detector = amr_sensors.person_detector:main',
            'person_follower = amr_sensors.person_follower:main',
            'person_lidar_detector = amr_sensors.person_lidar_detector:main',
        ],
    },
)
