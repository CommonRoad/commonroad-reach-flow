# needed to install irl as a stand-alone package in the ci cd pipeline without adding the module to the pyproject.toml
# todo: add to the pyproject toml or keep it stand-alone only installable for the ci cd pipeline?

from setuptools import setup, find_packages

setup(
    name="irl",
    version="0.1.0",
    description="Inverse Reinforcement Learning utilities for CommonRoad Reach Flow",
    author="CommonRoad Team",
    packages=find_packages(),
    install_requires=[],
    python_requires=">=3.10",
)
