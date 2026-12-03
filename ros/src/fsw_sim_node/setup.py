from setuptools import find_packages, setup

package_name = "fsw_sim_node"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Melih Akay",
    maintainer_email="melih.akay@metu.edu.tr",
    description="ROS 2 simulator bridge node wrapping C++20 fsw_core.",
    license="TODO",
    entry_points={
        "console_scripts": [
            "fsw_sim_node = fsw_sim_node.sim_node:main",
        ],
    },
)
