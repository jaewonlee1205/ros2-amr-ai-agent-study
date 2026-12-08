from glob import glob
from setuptools import find_packages, setup

package_name = 'amr_mission'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/missions', glob('missions/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='student',
    maintainer_email='student@example.com',
    description='AMR mission nodes',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'battery_sim = amr_mission.battery_sim:main',
            'battery_monitor = amr_mission.battery_monitor:main',
            'charge_client = amr_mission.charge_client:main',
            'mission_executor = amr_mission.mission_executor:main',
        ],
    },
)
