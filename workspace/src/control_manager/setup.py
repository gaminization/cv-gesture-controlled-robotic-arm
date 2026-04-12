from setuptools import find_packages, setup

package_name = 'control_manager'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='garvarora',
    maintainer_email='garvarora@todo.todo',
    description='Centralized control manager for switching modes and executing IK',
    license='TODO: License declaration',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            'control_manager_node = control_manager.node:main'
        ],
    },
)
