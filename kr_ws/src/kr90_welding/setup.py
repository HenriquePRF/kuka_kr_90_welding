import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'kr90_welding'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.xacro')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'meshes', 'kr90', 'visual'),
            glob('meshes/kr90/visual/*.stl')),
        (os.path.join('share', package_name, 'meshes', 'kp2_hv500', 'visual'),
            glob('meshes/kp2_hv500/visual/*.stl')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='henrique',
    maintainer_email='henriqueprfragoso.20231@poli.ufrj.br',
    description='KUKA KR 90 R2700 pro + KP2-HV500 simulation',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'kinematic_sim = kr90_welding.sim_node:main',
            'tune_and_compare = kr90_welding.tune_and_compare:main',
        ],
    },
)
