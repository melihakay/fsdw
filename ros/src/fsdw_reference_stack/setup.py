from setuptools import find_packages, setup

package_name = "fsdw_reference_stack"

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
    description="Minimal reference autonomy stack for FSD Workbench.",
    license="TODO",
    entry_points={
        "console_scripts": [
            "reference_stack = fsdw_reference_stack.stack_node:main",
        ],
    },
)
