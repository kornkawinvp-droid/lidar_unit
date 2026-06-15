from setuptools import find_packages, setup
from glob import glob
import os

package_name = 'lidar_unit'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share',package_name,'launch'),
        glob('launch/*.launch.py')),
        (os.path.join('share',package_name,'config'),
        glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='kornkawin',
    maintainer_email='kornkawin_th@cmu.ac.th',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'scan_guard = lidar_unit.scan_guard:main',
        ],
    },
)
