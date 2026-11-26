"""Load case YAML and write resolved ros2_control parameters for an experiment."""
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory


def load_config(case):
    path = Path(get_package_share_directory('fr3_hmfc')) / 'config' / f'{case}.yaml'
    return yaml.safe_load(path.read_text())


def write_controller_config(path, name, plugin, parameters, update_rate=None, base=None):
    config = yaml.safe_load(base.read_text()) if base else {
        'controller_manager': {'ros__parameters': {
            'update_rate': update_rate,
            'joint_state_broadcaster': {'type': 'joint_state_broadcaster/JointStateBroadcaster'},
        }},
    }
    config['controller_manager']['ros__parameters'][name] = {'type': plugin}
    config[name] = {'ros__parameters': parameters}
    path.write_text(yaml.safe_dump(config))
    return config
