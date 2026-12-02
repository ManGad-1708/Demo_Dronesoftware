from setuptools import setup

setup(
    name="flight_interface_px4",
    version="0.1.0",
    packages=["flight_interface_px4"],
    data_files=[("share/ament_index/resource_index/packages", ["resource/flight_interface_px4"]),
                ("share/flight_interface_px4", ["package.xml"])],
    install_requires=["setuptools"],
    entry_points={"console_scripts": [
        "hover_test = flight_interface_px4.hover_test:main",
        "sar_autonomy_node = flight_interface_px4.sar_autonomy_node:main",
    ]},
)
