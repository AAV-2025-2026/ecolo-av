from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'aav_sim_models'


def tree(folder):
    """Install every file under folder, keeping its layout (the models' meshes, pictures)."""
    return [(os.path.join('share', package_name, root), [os.path.join(root, f) for f in files])
            for root, _, files in os.walk(folder) if files]


setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf') + glob('worlds/*.lanes.yaml')),
        *tree('worlds/proving_ground'),
        # The road world's trees (tools/road_world.py).
        *tree('worlds/road'),
        # The lot world's trees (tools/lot_world.py): RUN ALL's lot.
        *tree('worlds/lot'),
        # The road world's lane layer (a tiles folder of its own: the lane layer plan, step 6).
        *tree('worlds/road.lanemap'),
        *tree('models'),
        *tree('robots'),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='AAV 2026-27 team',
    maintainer_email='aav-team@todo.invalid',
    description="Ravensim's worlds, models and car nodes, behind the real car's topics.",
    license='TODO',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'truth_localizer = aav_sim_models.truth_localizer:main',
        ],
    },
)
