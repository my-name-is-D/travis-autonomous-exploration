#!/usr/bin/env python3
"""Write the exploration node's launch-assembled parameters to a ROS params YAML.

For headless system-test runs that start the node with `ros2 run ... --params-file`
(so per-run override files can be stacked after it) instead of exploration.launch.py.
The values come from the launch file's own _resolve_map_paths and _build_node_params,
so they are exactly what `ros2 launch exploration exploration.launch.py map_dir:=...
nav2_params:=...` would pass. Run inside the container (ROS sourced).

usage: node_params_for_run.py <out.yaml> <map_dir> <nav2_params.yaml>
"""
import importlib.util
import sys
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory

out, map_dir, nav2_params = sys.argv[1:4]
share = Path(get_package_share_directory('exploration'))
spec = importlib.util.spec_from_file_location('exploration_launch', share / 'launch' / 'exploration.launch.py')
launch = importlib.util.module_from_spec(spec)
spec.loader.exec_module(launch)

perception_cfg = Path(get_package_share_directory('perception')) / 'config' / 'perception_system_parameters.yaml'
map_file_path, map_yaml_path = launch._resolve_map_paths(map_dir)
params = launch._build_node_params(str(perception_cfg), nav2_params, map_file_path, map_yaml_path)
Path(out).write_text(yaml.safe_dump({'exploration_node': {'ros__parameters': params}}, sort_keys=False))
print(f'wrote {out}: ' + ', '.join(f'{k}={v}' for k, v in params.items()))
