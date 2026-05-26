from setuptools import find_packages, setup


setup(
    name="lerobot_robot_piper_pika",
    version="0.1.0",
    description="LeRobot plugin for Piper + Pika leader/follower teleoperation.",
    packages=find_packages(include=["lerobot_robot_piper_pika", "lerobot_robot_piper_pika.*"]),
    python_requires=">=3.12",
)
