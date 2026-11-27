from glob import glob

from setuptools import setup

package_name = 'officina_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='gianmarcoiovino',
    maintainer_email='todo@todo.todo',
    description='Utility di simulazione officina',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'props_manager = officina_sim.props_manager:main',
            'workpiece_sdf = officina_sim.workpiece_sdf:main',
            'generate_aruco_textures = officina_sim.generate_aruco_textures:main',
            'check_workpiece_tags = officina_sim.check_workpiece_tags:main',
            'cell_scene = officina_sim.cell_scene:main',
        ],
    },
)
