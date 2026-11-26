from glob import glob

from setuptools import setup

package_name = 'vineyard_nav'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    package_data={package_name: ['web/*.html']},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='aditya',
    maintainer_email='adigateway@gmail.com',
    description='Autonomous vineyard navigation',
    license='MIT',
    entry_points={
        'console_scripts': [
            'row_recorder = vineyard_nav.row_recorder:main',
            'plan_route = vineyard_nav.plan_route:main',
            'row_follower = vineyard_nav.row_follower_node:main',
            'follow_row = vineyard_nav.follow_row:main',
            'drive_route = vineyard_nav.drive_route:main',
            'mission = vineyard_nav.mission_node:main',
            'livox_to_scan = vineyard_nav.livox_to_scan:main',
            'corridor = vineyard_nav.corridor_node:main',
            'corridor_sim = vineyard_nav.corridor_sim:main',
            'vineyard_mode = vineyard_nav.vineyard_node:main',
            'vineyard_mode_sim = vineyard_nav.vineyard_mode_sim:main',
        ],
    },
)
