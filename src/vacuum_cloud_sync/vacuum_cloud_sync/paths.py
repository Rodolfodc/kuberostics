"""Default paths of the cloud sync (spec 009b-R07, plan "Paths"). Pure: the environment is a parameter."""
import os
from typing import Mapping, Optional


def _ros_home(environ: Mapping[str, str]) -> str:
    home = environ.get('ROS_HOME')
    return os.path.expanduser(home) if home else os.path.expanduser('~/.ros')


def resolve_policy_path(value: Optional[str], environ: Optional[Mapping[str, str]] = None) -> str:
    """One absolute path for cloud_sync and escape_server: empty means `$ROS_HOME/vacuum/escape_policy.json`,
    else `~/.ros/vacuum/escape_policy.json`; a given path is `~`-expanded and made absolute."""
    environ = os.environ if environ is None else environ
    if value and value.strip():
        return os.path.abspath(os.path.expanduser(value.strip()))
    return os.path.abspath(os.path.join(_ros_home(environ), 'vacuum', 'escape_policy.json'))


def resolve_spool_dir(value: Optional[str], environ: Optional[Mapping[str, str]] = None) -> str:
    """Empty means `$ROS_HOME/vacuum/cloud_sync`, else `~/.ros/vacuum/cloud_sync`."""
    environ = os.environ if environ is None else environ
    if value and value.strip():
        return os.path.abspath(os.path.expanduser(value.strip()))
    return os.path.abspath(os.path.join(_ros_home(environ), 'vacuum', 'cloud_sync'))
