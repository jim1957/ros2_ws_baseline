from setuptools import find_packages, setup
import glob

package_name = 'mirobot_description'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/robot_description.launch.py']),
        ('share/' + package_name + '/launch', ['launch/full_robot_description.launch.py']),


        ('share/' + package_name + '/launch', ['launch/robot_description_step_two_pt_three.launch.py']),
        ('share/' + package_name + '/launch', ['launch/robot_description_step_three_pt_two.launch.py']),
        ('share/' + package_name + '/launch', ['launch/robot_description_step_four_pt_three.launch.py']),
        ('share/' + package_name + '/urdf', ['urdf/mirobot_description.urdf']),
        ('share/' + package_name + '/rviz', ['rviz/mirobot.rviz']),
        ('share/' + package_name + '/meshes', glob.glob('meshes/*.STL')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ron',
    maintainer_email='rbryant@uvm.edu',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
        ],
    },
)
