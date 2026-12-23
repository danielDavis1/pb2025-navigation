from setuptools import setup

package_name = 'pb2025_fake_gps_sim'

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
    description='Fake GPS vehicle simulator skeleton.',
    license='Apache-2.0',
    entry_points={'console_scripts': ['fake_gps_vehicle_sim_node = pb2025_fake_gps_sim.fake_gps_vehicle_sim_node:main']},
)
