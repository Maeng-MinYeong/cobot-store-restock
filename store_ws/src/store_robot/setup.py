from glob import glob
from setuptools import setup

setup(
    name='store_robot',
    version='0.1.0',
    packages=['store_robot'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/store_robot']),
        ('share/store_robot', ['package.xml']),
        ('share/store_robot/config', glob('config/*.yaml')),
        ('share/store_robot/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        f'{n} = store_robot.{n}:main' for n in
        ('store_server', 'wrist_vision', 'table_hands', 'robot_link', 'task_planner', 'safety', 'owner_ui', 'handeye', 'teach')
    ]},
)
