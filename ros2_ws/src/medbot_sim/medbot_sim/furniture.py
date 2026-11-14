"""Furniture layout and footprint geometry (config/furniture.yaml), ROS-free.

Used by the simulator nodes (spawning, ground truth, the SLAM scan mask) and by
the evaluation harness (is the robot next to the RIGHT table?). A footprint is
an axis-aligned box in the model frame, [xmin, ymin, xmax, ymax]; a pose is
(x, y, yaw) in whatever frame the caller works in.
"""

import math
import os

CONFIG_NAME = 'furniture.yaml'


def default_path():
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('medbot_sim'), 'config', CONFIG_NAME)


def load(path=None):
    import yaml   # lazy: the geometry below also serves host-side analysis
    with open(path or default_path(), encoding='utf-8') as f:
        data = yaml.safe_load(f)
    for name, inst in data.get('instances', {}).items():
        if inst['type'] not in data['types']:
            raise ValueError('%s: unknown furniture type %r' % (name, inst['type']))
    for name, inst in data.get('props', {}).items():
        if inst['type'] not in data.get('prop_types', {}):
            raise ValueError('%s: unknown prop type %r' % (name, inst['type']))
        if name in data.get('instances', {}):
            raise ValueError('%s: both a furniture instance and a prop' % name)
    return data


def prop_names(layout):
    """Fault props (A4): spawned, bridged and masked like furniture, nothing else."""
    return tuple(layout.get('props', {}))


def prop_footprint(layout, name):
    return layout['prop_types'][layout['props'][name]['type']]['footprint']


def entity_names(layout):
    """Every model the simulator manages from this file: furniture, then props."""
    return tuple(layout.get('instances', {})) + prop_names(layout)


def entity(layout, name):
    """(instance entry, type entry) of a furniture instance or a prop."""
    if name in layout.get('instances', {}):
        inst = layout['instances'][name]
        return inst, layout['types'][inst['type']]
    inst = layout['props'][name]
    return inst, layout['prop_types'][inst['type']]


def entity_footprint(layout, name):
    return entity(layout, name)[1]['footprint']


def instance_footprint(layout, name):
    return layout['types'][layout['instances'][name]['type']]['footprint']


def instance_category(layout, name):
    return layout['types'][layout['instances'][name]['type']]['category']


def to_local(px, py, pose):
    x, y, yaw = pose
    dx, dy = px - x, py - y
    c, s = math.cos(yaw), math.sin(yaw)
    return c * dx + s * dy, -s * dx + c * dy


def to_world(lx, ly, pose):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return x + c * lx - s * ly, y + s * lx + c * ly


def corners(footprint, pose):
    """The four footprint corners in the pose's frame, counter-clockwise."""
    x0, y0, x1, y1 = footprint
    return [to_world(lx, ly, pose) for lx, ly in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))]


def signed_distance(px, py, footprint, pose):
    """Distance from a point to the footprint edge; negative inside."""
    lx, ly = to_local(px, py, pose)
    x0, y0, x1, y1 = footprint
    dx = max(x0 - lx, 0.0, lx - x1)
    dy = max(y0 - ly, 0.0, ly - y1)
    if dx > 0.0 or dy > 0.0:
        return math.hypot(dx, dy)
    return -min(lx - x0, x1 - lx, ly - y0, y1 - ly)


def bounding_radius(footprint):
    x0, y0, x1, y1 = footprint
    return max(math.hypot(x, y) for x in (x0, x1) for y in (y0, y1))


def centre(footprint, pose):
    x0, y0, x1, y1 = footprint
    return to_world((x0 + x1) / 2.0, (y0 + y1) / 2.0, pose)
