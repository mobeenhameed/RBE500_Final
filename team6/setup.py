from setuptools import find_packages, setup

package_name = 'team6_ik'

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
    maintainer='elliot',
    maintainer_email='egreese@wpi.edu',
    description='TODO: Package description',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'IK_Node = team6_ik.IK_Node:main'
            'ik_node = team6_ik.team6_iknode:main'
        ],
    },
)
