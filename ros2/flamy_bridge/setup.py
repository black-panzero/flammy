from setuptools import setup

setup(
    name="flamy_bridge",
    version="0.1.0",
    packages=["flamy_bridge"],
    data_files=[("share/ament_index/resource_index/packages", ["resource/flamy_bridge"]),
                ("share/flamy_bridge", ["package.xml"])],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={"console_scripts": ["bridge = flamy_bridge.bridge:main"]},
)
