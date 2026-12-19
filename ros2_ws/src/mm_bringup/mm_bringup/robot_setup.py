"""Reads config/setup.yaml for the launch files and the tests."""
from pathlib import Path

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory


def load():
    """Return the content of setup.yaml."""
    file = Path(get_package_share_directory('mm_bringup')) / 'config/setup.yaml'
    return yaml.safe_load(file.read_text())


def path(entry):
    """Return the file that an entry {package, file} names."""
    return str(Path(get_package_share_directory(entry['package'])) / entry['file'])


def urdf_text():
    """Return the robot's URDF. A xacro file is expanded."""
    return xacro.process_file(path(load()['robot']['urdf'])).toxml()
