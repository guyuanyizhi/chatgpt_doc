from setuptools import setup

setup(
    name="carto_guard",
    version="2.0.0",
    packages=["carto_guard"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/carto_guard"]),
        ("share/carto_guard", ["package.xml"]),
    ],
    entry_points={"console_scripts": ["guard = carto_guard.node:main"]},
)
