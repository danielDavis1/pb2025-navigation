from setuptools import setup

package_name = 'pb2025_cmd_vel_safety_gate'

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
    description='Command velocity safety gate skeleton.',
    license='Apache-2.0',
    entry_points={'console_scripts': ['cmd_vel_safety_gate_node = pb2025_cmd_vel_safety_gate.cmd_vel_safety_gate_node:main']},
)
