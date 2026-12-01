from glob import glob

from setuptools import setup

package_name = "gsnet_grasp"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Sirui Meng",
    maintainer_email="337069625+SiruiMeng@users.noreply.github.com",
    description="ROS 2 wrapper for GSNet (graspness) 6-DoF grasp detection.",
    license="Apache-2.0",
    # colcon finds pytest through extras_require["test"]; newer setuptools ignores tests_require
    extras_require={"test": ["pytest"]},
    entry_points={
        "console_scripts": [
            "grasp_detector = gsnet_grasp.grasp_detector_node:main",
            "depth_replay = gsnet_grasp.depth_replay_node:main",
            "camera_pose_tf = gsnet_grasp.camera_pose_tf_node:main",
        ],
    },
)
