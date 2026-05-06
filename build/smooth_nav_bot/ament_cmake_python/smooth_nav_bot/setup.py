from setuptools import find_packages
from setuptools import setup

setup(
    name='smooth_nav_bot',
    version='1.0.0',
    packages=find_packages(
        include=('smooth_nav_bot', 'smooth_nav_bot.*')),
)
