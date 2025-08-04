from setuptools import setup

package_name = 'head_pose_estimator'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        # Register the package with the ROS index
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),

        # Install the package.xml
        ('share/' + package_name, ['package.xml']),

        # Install the launch file
        ('share/' + package_name + '/launch', ['launch/head_pose_estimator.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='your_name',
    maintainer_email='your@email.com',
    description='6DoF Head Pose Estimator using MediaPipe and RealSense RGB+D',
    license='MIT',
    entry_points={
        'console_scripts': [
            'head_pose_node = head_pose_estimator.head_pose_node:main',
        ],
    },
)

