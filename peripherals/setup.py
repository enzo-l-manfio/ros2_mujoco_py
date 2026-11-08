from setuptools import find_packages, setup

package_name = 'peripherals'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Enzo Larger Manfio',
    maintainer_email='enzo_l_manfio@protonmail.com',
    description='package with nodes for interfacing with peripherals',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'mouse_pub = peripherals.mouse_pub:main'
        ],
    },
)
