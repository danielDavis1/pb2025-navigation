from setuptools import setup

package_name = 'pb2025_gps_path_follower'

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
    description='GPS path follower skeleton for PB2025 GPS missions.',
    license='Apache-2.0',
    entry_points={'console_scripts': ['gps_path_follower_node = pb2025_gps_path_follower.gps_path_follower_node:main']},
)
