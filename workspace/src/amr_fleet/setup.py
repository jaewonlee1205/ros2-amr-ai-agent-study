from setuptools import find_packages, setup

package_name = 'amr_fleet'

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
    description='경량 Fleet Manager: 작업 할당, 공유 구역 예약, 교착 탐지, 가상 엘리베이터, 관제 REST API',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'fleet_manager = amr_fleet.fleet_manager_node:main',
            'fleet_api = amr_fleet.fleet_api_node:main',
            'vda5050_demo = amr_fleet.vda5050:main',
        ],
    },
)
