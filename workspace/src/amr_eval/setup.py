from setuptools import find_packages, setup

package_name = 'amr_eval'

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
    description='AMR KPI tools',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'map_stats = amr_eval.map_stats:main',
            'map_iou = amr_eval.map_iou:main',
            'gt_from_sdf = amr_eval.gt_from_sdf:main',
            'loc_error = amr_eval.loc_error:main',
            'map_defects = amr_eval.map_defects:main',
            'odom_drift = amr_eval.odom_drift:main',
            'mission_report = amr_eval.mission_report:main',
            'kpi_report = amr_eval.kpi_report:main',
        ],
    },
)
