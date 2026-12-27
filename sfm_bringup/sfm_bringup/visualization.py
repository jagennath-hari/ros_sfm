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
        'Map': profile['outputs']['cloud'],
        'Scene graph': profile['outputs']['scene_graph_markers'],
        'Camera trajectory': profile['outputs']['trajectory'],
        'RGB image': profile['topics']['rgb'],
        'Sparse depth': profile['topics']['depth'],
        'Dense depth': profile['topics']['depth_gpu'],
        'Semantic overlay': profile['outputs']['overlay'],
        'LiDAR alignment': profile['topics']['alignment'],
    }
    for display in manager['Displays']:
        if display['Name'] in routes:
            display['Topic']['Value'] = resolve_name(profile, routes[display['Name']])
        if display['Name'] == 'Semantic overlay':
            display['Enabled'] = display['Value'] = profile['mapper'].get('use_gpu_semantics', False)
        if display['Name'] == 'Dense depth':
            display['Enabled'] = display['Value'] = profile['mapper'].get('use_gpu_depth', False)
        if display['Name']=='Map' and profile['mapper'].get('use_gpu_semantics',False):
            display['Color Transformer']='FeatureRegions'
    destination = Path(destination)
    destination.write_text(yaml.safe_dump(config, sort_keys=False))
    return destination
