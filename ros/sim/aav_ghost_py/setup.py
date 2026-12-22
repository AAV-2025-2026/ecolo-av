from setuptools import find_packages, setup

package_name = 'aav_ghost_py'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='AAV 2026-27 team',
    maintainer_email='aav-team@todo.invalid',
    description=('ghost_obstacle in Python, the fall-back (ghost_impl:=python), '
                 'and the ghost command.'),
    license='TODO',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'ghost_obstacle = aav_ghost_py.ghost_obstacle:main',
            'ghost = aav_ghost_py.ghost_cli:main',
        ],
    },
)
