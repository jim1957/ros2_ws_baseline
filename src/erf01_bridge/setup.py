from setuptools import find_packages, setup

package_name = 'erf01_bridge'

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
    maintainer='jim',
    maintainer_email='jim@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
	     'heartbeat_pub = erf01_bridge.heartbeat_pub:main',
	     'cmd_listener = erf01_bridge.cmd_listener:main',
        ],
    },
)
