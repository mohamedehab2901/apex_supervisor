from setuptools import setup

package_name = "apex_supervisor"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", ["config/supervisor.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="APEX planning (Ehab)",
    maintainer_email="planning@apex.invalid",
    description="APEX supervisor: flags in, one state out, one command out on /drive.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            # added in step 6:  "supervisor = apex_supervisor.node:main",
        ],
    },
)
