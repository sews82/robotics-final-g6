from setuptools import setup

package_name = "duckie_sim"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Team G6",
    maintainer_email="team-g6@example.com",
    description="Isaac Sim Duckiebot nodes (R1, R2)",
    license="TODO",
    entry_points={
        "console_scripts": [
            "duckie_drive = duckie_sim.duckie_drive:main",
            "duckie_led = duckie_sim.duckie_led:main",
            "line_follower = duckie_sim.line_follower:main",
            "grab_frame = duckie_sim.grab_frame:main",
            "mission_manager = duckie_sim.mission_manager:main",
        ],
    },
)
