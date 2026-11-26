import os
from glob import glob

from setuptools import setup

package_name = "nvwa_lio_accuracy"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages",
         [os.path.join("resource", package_name)]),
        (os.path.join("share", package_name), ["package.xml"]),
        (os.path.join("share", package_name, "config"),
         glob(os.path.join("config", "*.yaml"))),
        (os.path.join("share", package_name, "launch"),
         glob(os.path.join("launch", "*.py"))),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="NVWA",
    maintainer_email="team@example.invalid",
    description="雷达里程计精度测试与路径位移打印（只观测，不控制）",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "accuracy_test = nvwa_lio_accuracy.accuracy_test:main",
            "plan_printer = nvwa_lio_accuracy.plan_printer:main",
        ],
    },
)
