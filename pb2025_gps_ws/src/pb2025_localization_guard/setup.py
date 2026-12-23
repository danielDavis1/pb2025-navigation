from setuptools import setup

package_name = 'pb2025_localization_guard'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='tom',
    maintainer_email='tom@example.com',
    description='GPS localization readiness guard skeleton.',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'localization_guard_node = pb2025_localization_guard.localization_guard_node:main',
        'mvp_tf_bridge_node = pb2025_localization_guard.mvp_tf_bridge_node:main',
        'smooth_pose_publisher_node = pb2025_localization_guard.smooth_pose_publisher_node:main',
        'gps_control_pose_filter_node = pb2025_localization_guard.gps_control_pose_filter_node:main',
    ]},
)
