from setuptools import find_packages, setup

package_name = 'pd_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools',
                      'pyserial'],
    zip_safe=True,
    maintainer='griffin',
    maintainer_email='griffin.huneke@gmail.com',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'current_controller = pd_control.current_controller:main',
            'joint4_recorder = pd_control.joint4_recorder:main',
        ],
    },
)
