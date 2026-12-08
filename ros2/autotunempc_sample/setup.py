import os
import subprocess
import sys

from setuptools import find_packages, setup
from setuptools.command.build_py import build_py as _build_py
from setuptools.command.develop import develop as _develop

package_name = "autotunempc_sample"
_here = os.path.dirname(os.path.abspath(__file__))
_script = os.path.join(_here, "scripts", "compile_codegen.sh")


def _compile():
    if os.environ.get("AUTOTUNE_SKIP_CODEGEN") == "1":
        return
    if not os.path.isfile(_script):
        return
    rc = subprocess.call(["bash", _script], cwd=_here, stdout=sys.stderr)
    if rc != 0:
        raise RuntimeError(
            f"compile_codegen.sh failed with exit code {rc} "
            "(install gcc/build-essential or set AUTOTUNE_SKIP_CODEGEN=1 to skip codegen)"
        )


class build_py(_build_py):
    def run(self):
        _compile()
        super().run()


class develop(_develop):
    def run(self):
        _compile()
        super().run()


setup(
    name=package_name,
    version="0.1.0",
    license="LicenseRef-AutoTuneMPC-Evaluation",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", ["config/mpc_params.yaml"]),
        ("share/" + package_name + "/rviz", ["rviz/mpc_controller.rviz"]),
        ("share/" + package_name + "/urdf", ["urdf/robot.urdf"]),
        ("share/" + package_name + "/launch", [
            "launch/mpc_controller.launch.py",
            "launch/nav2_bridge.launch.py",
        ]),
    ],
    install_requires=["setuptools", "numpy", "scipy", "casadi"],
    zip_safe=True,
    cmdclass={"build_py": build_py, "develop": develop},
    entry_points={
        "console_scripts": [
            "mpc_node = autotunempc_sample.mpc_node:main",
            "planner_node = autotunempc_sample.planner_node:main",
        ],
    },
)
