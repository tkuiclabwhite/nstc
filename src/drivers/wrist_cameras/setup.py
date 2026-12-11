from glob import glob

from setuptools import find_packages, setup

package_name = 'wrist_cameras'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='iclab',
    maintainer_email='iclab@example.com',
    description='兩腕 RealSense D435i 的 launch 與網頁看深度用的上色節點',
    license='TODO',
    entry_points={
        'console_scripts': [
            'depth_view = wrist_cameras.depth_view:main',
        ],
    },
)
