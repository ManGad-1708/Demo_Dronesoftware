from glob import glob

from setuptools import setup

setup(
    name="sar_bringup",
    version="0.1.0",
    packages=["sar_bringup"],
    data_files=[("share/ament_index/resource_index/packages", ["resource/sar_bringup"]),
                ("share/sar_bringup", ["package.xml"]),
                ("share/sar_bringup/launch", glob("launch/*.py"))],
    install_requires=["setuptools"],
)
