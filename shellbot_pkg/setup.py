# This setup.py and the modified file structure are based on https://roboticsbackend.com/ros-import-python-module-from-another-package/ to help import custom modules in a ROS package.

# shellbot_pkg/setup.py
from distutils.core import setup
from catkin_pkg.python_setup import generate_distutils_setup

d = generate_distutils_setup(
    packages=['shellbot_pkg'],
    package_dir={'': 'src'},
    requires=['rospy', 'std_msgs']
)

setup(**d)
