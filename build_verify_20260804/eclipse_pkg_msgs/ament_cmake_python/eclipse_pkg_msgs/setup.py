from setuptools import find_packages
from setuptools import setup

setup(
    name='eclipse_pkg_msgs',
    version='0.0.0',
    packages=find_packages(
        include=('eclipse_pkg_msgs', 'eclipse_pkg_msgs.*')),
)
