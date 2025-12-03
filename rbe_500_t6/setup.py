from setuptools import find_packages, setup

package_name = 'rbe_500_t6'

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
    maintainer='hylander',
    maintainer_email='stevenhyland1@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'basic_robot_control = rbe_500_t6.basic_robot_control:main',
            'ik_node = rbe_500_t6.ik:main',
            'fk_node = rbe_500_t6.fk:main',
            'goal_calc_node = rbe_500_t6.goal_calc:main',
            'vel_kinematics_srv = rbe_500_t6.vel_kinematics_srv:main',
            'incremental_joint_controller_node = rbe_500_t6.incremental_joint_controller:main',
            'ee_pose_recorder = rbe_500_t6.ee_pose_recorder:main',
        ],
    },
)
