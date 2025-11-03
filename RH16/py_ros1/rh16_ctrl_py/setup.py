from distutils.core import setup
from catkin_pkg.python_setup import generate_distutils_setup

# Configure Python package installation for rh16_ctrl_py
setup_args = generate_distutils_setup(
    packages=['rh16_ctrl_py'],
    package_dir={'': 'src'},
)

setup(**setup_args)