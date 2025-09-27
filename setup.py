from setuptools import find_packages, setup

package_name = 'my_motor_driver'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name + '/launch', ['launch/my_motor_driver.launch.py']),
        #('share/' + package_name + '/config', ['motor_driver/config/robot.urdf']),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='kieran',
    maintainer_email='kieran@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'process_node = my_motor_driver.dynamics_process:main',
            'test_node = my_motor_driver.test:main',
            'lifter_driver_node = my_motor_driver.dix_lifter_driver:main',
            'left_hand_driver_node = my_motor_driver.left_hand_driver:main'            

        ],
    },
)
