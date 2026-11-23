from setuptools import setup
setup(name="nvwa_common",version="0.1.0",packages=["nvwa_common"],package_dir={"nvwa_common":"."},
data_files=[("share/ament_index/resource_index/packages",["resource/nvwa_common"]),("share/nvwa_common",["package.xml"])],
install_requires=["setuptools","numpy"],maintainer="MEIC",maintainer_email="nvwa@example.invalid",
description="Pure Python geometry, tower events and state",license="Apache-2.0",zip_safe=True)
