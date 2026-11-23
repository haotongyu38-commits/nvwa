from setuptools import setup
name="nvwa_tr_assist"
setup(name=name,version="0.1.0",packages=[name],
data_files=[("share/ament_index/resource_index/packages",["resource/"+name]),
("share/"+name,["package.xml"]),
("share/"+name+"/launch",["launch/tr_meic_logo.launch.py"])],
install_requires=["setuptools"],zip_safe=True,
maintainer="MEIC",maintainer_email="nvwa@example.invalid",
description="TR MEIC LOGO pose assistance, no motor control",
license="Apache-2.0",
entry_points={"console_scripts":["logo_pose = nvwa_tr_assist.logo_pose_node:main"]})
