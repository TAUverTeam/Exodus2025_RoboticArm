from glob import glob
import os

from setuptools import find_packages, setup

package_name = "arm_lab_ui"


def tree(src: str, dst_root: str):
    """Install a directory tree as data_files, preserving sub-folders."""
    out = []
    for dirpath, _, files in os.walk(src):
        if files:
            rel = os.path.relpath(dirpath, src)
            dst = os.path.join(dst_root, rel) if rel != "." else dst_root
            out.append((dst, [os.path.join(dirpath, f) for f in files]))
    return out


setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml") + glob("config/*.rviz")),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "experiments"), glob("experiments/*.yaml")),
    ] + tree("arm_lab_ui/web", os.path.join("share", package_name, "web")),
    install_requires=["setuptools"],
    zip_safe=False,
    maintainer="TAUver arm team",
    maintainer_email="noreply@example.com",
    description="Lab UI for running experiments on the Exodus arm (modular backend + web UI)",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "lab_ui = arm_lab_ui.main:main",
        ],
    },
)
