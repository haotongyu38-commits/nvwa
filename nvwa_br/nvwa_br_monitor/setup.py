from setuptools import setup
name="nvwa_br_monitor"
setup(name=name,version="0.1.0",packages=[name],
data_files=[("share/ament_index/resource_index/packages",["resource/"+name]),
("share/"+name,["package.xml"]),("share/"+name+"/launch",["launch/tower_monitor.launch.py"])],
install_requires=["setuptools"],zip_safe=True,maintainer="MEIC",maintainer_email="nvwa@example.invalid",
description="ROS2 tower observation verification and event publisher",license="Apache-2.0",
entry_points={"console_scripts":["tower_monitor = nvwa_br_monitor.tower_monitor:main","tower_site_frames = nvwa_br_monitor.site_tf:main"]})
