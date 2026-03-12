from setuptools import find_packages, setup

package_name = "mirobot_control"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/resource", ["resource/Background.png"]),
        ("share/" + package_name + "/launch", ["launch/ctrl.launch.py"]),
    ],
    install_requires=["setuptools", "ikpy"],
    zip_safe=True,
    maintainer="Your name",
    maintainer_email="Your name@todo.todo",
    description="TODO: Package description",
    license="TODO: License declaration",
    extras_require={
        "test": [
            "pytest",
        ],
    },
    entry_points={
        "console_scripts": [
            "mirobot_driver = mirobot_control.mirobot_driver:main",
            "gui_bridge = mirobot_control.gui_bridge:main",
            "mirobot_ik_solver = mirobot_control.mirobot_ik_solver:main",
            "mirobot_cartesian_sender = mirobot_control.mirobot_cartesian_sender:main",
            "mirobot_commander = mirobot_control.mirobot_commander:main",
            "mirobot_pure_pursuit = mirobot_control.mirobot_pure_pursuit:main",
            "mirobot_draw = mirobot_control.mirobot_draw:main",
            "draw_listener = mirobot_control.draw_listener:main",
            "path_plotter = mirobot_control.path_plotter:main",
            "path_plotter2 = mirobot_control.path_plotter2:main",
        ],
    },
)
