from setuptools import setup

setup(
    name='construction_sim_bridge', version='0.1.0',
    packages=['construction_sim_bridge'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/construction_sim_bridge']),
        ('share/construction_sim_bridge', ['package.xml']),
    ],
    entry_points={'console_scripts': [
        'isaac-adapter=construction_sim_bridge.node:main',
        'sim-localizer=construction_sim_bridge.localizer:main',
        'sim-visualizer=construction_sim_bridge.visualizer:main',
    ]},
)
