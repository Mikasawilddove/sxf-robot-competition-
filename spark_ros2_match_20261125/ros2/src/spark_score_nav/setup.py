from setuptools import setup

setup(
    name="spark_score_nav",
    version="0.1.0",
    packages=["spark_score_nav"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/spark_score_nav"]),
        ("share/spark_score_nav", ["package.xml"]),
    ],
    entry_points={"console_scripts": [
        "preview = spark_score_nav.preview:main",
        "grasp_place_preview = spark_score_nav.handoff_node:main",
    ]},
)
