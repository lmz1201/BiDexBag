"""Report the selected simulator environment without starting ROS or MuJoCo."""
import platform
import sys
from importlib import metadata, util
from os import environ


def version(module, distribution):
    try:
        spec = util.find_spec(module)
        if spec is None:
            return "not importable"
        return metadata.version(distribution)
    except metadata.PackageNotFoundError:
        return "module found, distribution version unavailable"


if __name__ == "__main__":
    try:
        system = platform.freedesktop_os_release()["PRETTY_NAME"]
    except (OSError, KeyError, AttributeError):
        system = platform.platform()
    print("OS", system)
    print("Python", platform.python_version(), sys.executable)
    print("ROS 2", environ.get("ROS_DISTRO", "environment not sourced"))
    for module, package in (("mujoco", "mujoco"), ("numpy", "numpy"),
                            ("scipy", "scipy"), ("sklearn", "scikit-learn"),
                            ("pinocchio", "pin"), ("nlopt", "nlopt")):
        print(module, version(module, package))
