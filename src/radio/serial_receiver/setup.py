# 来源：按 catkin 的 Python 安装约定导出共用串口模块。
from setuptools import setup
from catkin_pkg.python_setup import generate_distutils_setup

setup(**generate_distutils_setup(packages=['et3_serial_receiver'], package_dir={'': 'src'}))
