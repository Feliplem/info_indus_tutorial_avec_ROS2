from setuptools import find_packages, setup

package_name = "five_bars_trace"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    extras_require={"test": ["pytest"]},
    zip_safe=True,
    maintainer="TODO",
    maintainer_email="todo@example.com",
    description="Enregistrement d'un dessin et calcul de l'écart avec le tracé demandé",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "record = five_bars_trace.record_node:main",
        ],
    },
)
