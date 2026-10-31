from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'mujoco'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*'))
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Enzo L. Manfio',
    maintainer_email='Enzo L. Manfio@todo.todo',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'mujoco_node = mujoco.mujoco_node:main',
            'mouse_joint_pub = mujoco.mouse_joint_pub:main',
        ],
    },
)
