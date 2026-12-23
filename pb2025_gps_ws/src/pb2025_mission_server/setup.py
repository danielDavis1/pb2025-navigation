from setuptools import setup

package_name = 'pb2025_mission_server'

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
    description='Mission state and path loading skeleton for PB2025 GPS missions.',
    license='Apache-2.0',
    entry_points={'console_scripts': ['mission_server_node = pb2025_mission_server.mission_server_node:main']},
)
