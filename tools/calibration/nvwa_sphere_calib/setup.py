from glob import glob
import os

from setuptools import find_packages, setup

package_name = "nvwa_sphere_calib"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        (os.path.join("share", package_name), ["package.xml"]),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
        (os.path.join("share", package_name), glob("README.md")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="nvwa",
    maintainer_email="haotongyu38@gmail.com",
    description="球靶联合标定（2 深度相机 + MID360）",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            # 观测：订阅传感器，检球，落 JSON
            "sphere_calib_observer = nvwa_sphere_calib.observer_node:main",
            # 求解：读 JSON，出外参 + 精度报告
            "sphere_calib_solve = nvwa_sphere_calib.solve:main",
            # 合成自检：无硬件、无 ROS 也能验证算法与输出格式
            "sphere_calib_selftest = nvwa_sphere_calib.selftest:main",
        ],
    },
)
