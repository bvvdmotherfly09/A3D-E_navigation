from glob import glob
from setuptools import find_packages, setup

package_name = 'a3d_nav'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='UGV Sim',
    maintainer_email='dev@example.com',
    description='A3D attractive free-space field navigation for the tracked UGV',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'a3d_node = a3d_nav.a3d_node:main',
            'plot_a3d_run = a3d_nav.plot_run:main',
            'plot_a3d_debug = a3d_nav.plot_debug:main',
        ],
    },
)
