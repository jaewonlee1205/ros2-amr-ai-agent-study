from setuptools import find_packages, setup

package_name = 'amr_safety'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='student',
    maintainer_email='student@example.com',
    description='AMR 안전·상태 감시: 속도 명령 가드, 센서 상태 감시',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'cmd_vel_guard = amr_safety.cmd_vel_guard:main',
            'sensor_health = amr_safety.sensor_health:main',
            'scan_inspect = amr_safety.scan_inspect:main',
            'imu_check = amr_safety.imu_check:main',
        ],
    },
)
