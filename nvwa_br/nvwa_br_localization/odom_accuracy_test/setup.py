from setuptools import find_packages, setup

package_name = 'odom_accuracy_test'

setup(
    name=package_name,
    version='0.4.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='yht',
    maintainer_email='yht@example.com',
    description='Real-robot odometry accuracy tester with terminal and Matplotlib dashboard',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'odom_accuracy_test = odom_accuracy_test.odom_accuracy_test_node:main',
            'odom_accuracy_ui = odom_accuracy_test.odom_accuracy_ui_node:main',
        ],
    },
)
