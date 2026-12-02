from setuptools import find_packages, setup

package_name = 'amr_practice'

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
    maintainer='TinnTan',
    maintainer_email='336075891+TinnTan@users.noreply.github.com',
    description='ROS 2 Jazzy mobile robot practice.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'listener = amr_practice.listener:main',
            'explore_to_goal = amr_practice.explore_to_goal:main',
        ],
    },
)
