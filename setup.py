from setuptools import find_packages, setup

package_name = 'imu_hw_interface'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/garrins_register_config', ["resource/" + package_name]),
        ('share/ament_index/resource_index/packages',['resource/' + package_name]),
        ('share/' + package_name + "/garrins_config", ['garrins_config/' + package_name + '.yaml']),
        ('share/' + package_name, ['package.xml']),
        ("share/" + package_name + "/launch",["launch/imu.launch.py"],),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nllortfer',
    maintainer_email='nllortfer@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'imu_hw_interface = imu_hw_interface.imu_hw_interface:main'
        ],
    },
)
