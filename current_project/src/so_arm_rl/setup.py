from glob import glob

from setuptools import find_packages, setup

package_name = 'so_arm_rl'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='taeyoung',
    maintainer_email='taeyoung@example.com',
    description='ROS 2 기반 SO-ARM-101 PPO 시뮬레이션 환경',
    license='Apache-2.0',
    tests_require=['pytest'],
)
