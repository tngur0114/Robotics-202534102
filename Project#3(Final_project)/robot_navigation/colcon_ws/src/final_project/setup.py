from glob import glob
from setuptools import find_packages, setup

package_name = 'final_project'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.config')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/urdf', glob('urdf/*.urdf')),
        (
            'share/' + package_name + '/models/turtlebot3_burger',
            glob('models/turtlebot3_burger/*.sdf'),
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='tngur0114',
    maintainer_email='tngur0114@naver.com',
    description='LiDAR mapping, Nav2 recovery and PCB robot bringup.',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'odom_dynamic_tf = final_project.odom_dynamic_tf:main',
            'simple_escape = final_project.simple_escape:main',
            'simple_escape_baseline = final_project.simple_escape_baseline:main',
            'simple_escape_fixed = final_project.simple_escape_fixed:main',
        ],
    },
)
