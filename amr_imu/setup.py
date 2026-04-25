from setuptools import setup
import os
from glob import glob

package_name = 'amr_imu'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='npd',
    maintainer_email='npd@example.com',
    description='AMR IMU package',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'imu_node = amr_imu.imu_node:main',
        ],
    },
    data_files=[
        # Include launch files in the install/share/amr_imu/launch folder
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
)
