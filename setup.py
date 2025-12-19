from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'perception_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'worlds'),
            glob('worlds/*.world')),
        (os.path.join('share', package_name, 'urdf'),
            glob('urdf/*.urdf.xacro')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pichanok_k',
    maintainer_email='pichanokk.247@gmail.com',
    description='Perception module for patrol robot',
    license='',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'person_detector = perception_pkg.person_detector:main',
            'obstacle_detector = perception_pkg.obstacle_detector:main',
            'person_detector_rgb_only = perception_pkg.person_detector_rgb_only:main',
        ],
    },
)
