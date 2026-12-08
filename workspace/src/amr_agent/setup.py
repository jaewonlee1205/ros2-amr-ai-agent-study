from glob import glob

from setuptools import find_packages, setup

package_name = 'amr_agent'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/eval', glob('eval/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='student',
    maintainer_email='student@example.com',
    description='AI Agent: 자연어 지시 -> 도구 호출, 안전 계층, Mock LLM, 평가 세트, 장애 진단, 인식-플릿 연동',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'agent_cli = amr_agent.agent_cli:main',
            'agent_node = amr_agent.agent_node:main',
            'agent_eval = amr_agent.evaluate:main',
            'event_bridge = amr_agent.event_bridge:main',
            'e2e_run = amr_agent.e2e_run:main',
        ],
    },
)
