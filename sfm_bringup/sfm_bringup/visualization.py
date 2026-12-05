"""Configure RViz from the same topic routes used by the mapping components."""
from copy import deepcopy
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import yaml

from sfm_bringup.profile import resolve_name


def write_rviz_config(profile, destination, fixed_frame, tracked_frame):
    template = Path(get_package_share_directory('sfm_bringup'), 'rviz', 'mapping.rviz')
    config = yaml.safe_load(template.read_text())
    manager = config['Visualization Manager']
    manager['Global Options']['Fixed Frame'] = fixed_frame
    manager['Views']['Current']['Target Frame'] = tracked_frame
    manager['Views']['Saved'].insert(0, deepcopy(manager['Views']['Current']))
    routes = {
        'RGB map': profile['outputs']['cloud'],
        'Semantic labels': profile['outputs']['cloud'],
        'Camera trajectory': profile['outputs']['trajectory'],
        'Platform': profile['topics']['odometry'],
        'RGB image': profile['topics']['rgb'],
        'Sparse depth': profile['topics']['depth'],
    }
    for display in manager['Displays']:
        if display['Name'] in routes:
            display['Topic']['Value'] = resolve_name(profile, routes[display['Name']])
    destination = Path(destination)
    destination.write_text(yaml.safe_dump(config, sort_keys=False))
    return destination
