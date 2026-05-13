from setuptools import setup

package_name = 'city_taxi_sim'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/city_taxi_sim.launch.py']),
        ('share/' + package_name + '/rviz', ['rviz/city_taxi_sim.rviz']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='student',
    maintainer_email='student@example.com',
    description='RViz-based city taxi simulation with simple traffic rules',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'city_world_node = city_taxi_sim.city_world_node:main',
            'taxi_node = city_taxi_sim.taxi_node:main',
        ],
    },
)
