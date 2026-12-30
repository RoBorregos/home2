import os

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="embeddings",
                executable="knowledge_base.py",
                name="knowledge_base",
                output="screen",
                emulate_tty=True,
            ),
            Node(
                package="embeddings",
                executable="postgres_service.py",
                name="postgres_service",
                parameters=[
                    {
                        "asr_matching": os.getenv("HRI_ASR_MATCHING", "false").lower()
                        == "true"
                    }
                ],
                output="screen",
                emulate_tty=True,
            ),
        ]
    )
