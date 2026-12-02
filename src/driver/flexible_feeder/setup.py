from glob import glob
from setuptools import find_packages, setup


setup(
    name="flexible_feeder",
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/flexible_feeder"]),
        ("share/flexible_feeder", ["package.xml"]),
        ("share/flexible_feeder/launch", glob("launch/*.launch.py")),
        ("share/flexible_feeder/config/ros", ["../../../config/ros/flexible_feeder.yaml"]),
    ],
    install_requires=["setuptools"],
    tests_require=["pytest"],
    zip_safe=True,
    maintainer="RealMan maintainers",
    maintainer_email="maintainer@example.com",
    description="Fixed-duration serial trigger for the flexible feeder.",
    license="BSD-3-Clause",
    entry_points={"console_scripts": ["flexible_feeder_node = flexible_feeder.node:main"]},
)
