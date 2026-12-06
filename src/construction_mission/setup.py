from setuptools import setup

setup(
    name='construction_mission', version='0.1.0',
    packages=['construction_mission'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/construction_mission']),
        ('share/construction_mission', ['package.xml']),
    ],
    entry_points={'console_scripts': [
        'mission-server=construction_mission.node:main',
        'mission-run=construction_mission.client:main',
    ]},
)
