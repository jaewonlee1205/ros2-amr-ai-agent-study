from setuptools import find_packages, setup

package_name = 'amr_nav'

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
    description='Nav2 tools for AMR',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'goto = amr_nav.goto:main',
            'patrol = amr_nav.patrol:main',
            'check_places = amr_nav.check_places:main',
            'loc_monitor = amr_nav.loc_monitor:main',
            'benchmark = amr_nav.benchmark:main',
            'bench_report = amr_nav.bench_report:main',
            'zone_mask = amr_nav.zone_mask:main',
        ],
    },
)
