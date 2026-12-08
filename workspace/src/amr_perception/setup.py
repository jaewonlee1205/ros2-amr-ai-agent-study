from glob import glob
from setuptools import find_packages, setup

package_name = 'amr_perception'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='student',
    maintainer_email='student@example.com',
    description='AMR perception nodes',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'color_detector = amr_perception.color_detector:main',
            'odom_imu_compare = amr_perception.odom_imu_compare:main',
            'frame_probe = amr_perception.frame_probe:main',
            'semantic_mapper = amr_perception.semantic_mapper:main',
            'semantic_diff = amr_perception.semantic_diff:main',
        ],
    },
)
