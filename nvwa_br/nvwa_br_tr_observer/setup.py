from setuptools import setup

package_name = "nvwa_br_tr_observer"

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
    maintainer="MEIC",
    maintainer_email="nvwa@example.invalid",
    description="BR-side read-only visual observation of TR inventory and state",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "br_tr_inventory_observer = nvwa_br_tr_observer.inventory_node:main",
        ],
    },
)
