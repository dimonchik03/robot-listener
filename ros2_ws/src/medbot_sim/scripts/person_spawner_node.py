#!/usr/bin/env python3
"""Spawn and reposition the person models and the furniture between trials.

Spawned at runtime rather than baked into the world, because the evaluation
sweep needs dozens of poses per session and the defense demo needs the person
to appear only in scene 3.

Talks to Gazebo through the `gz service` CLI rather than the ros_gz service
bridge. Both were checked on this image; the CLI is the one that is certain to
work, it ships with ros-gz, and the whole harness is blocked on this single
capability - so it gets the dependable path, not the elegant one.

Furniture (medbot_sim/config/furniture.yaml) is spawned here at start-up from
the Fuel-based templates in models/furniture and can be moved with
/sim/place_object or put back with /sim/reset_furniture - the object-search
scenes need "the table was moved after the robot learned where it was".

IMPORTANT: only people and furniture are ever moved. Teleporting the ROBOT would break
odometry and SLAM continuity (/odom would jump and slam_toolbox would fight
it), silently poisoning every metric collected afterwards. Trials that need a
different robot pose send it a Nav2 goal instead.
"""

import math
import os
import subprocess
import sys
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from std_srvs.srv import Trigger

from medbot_sim import furniture
from robot_msgs.srv import PlaceObject, PlacePerson

WORLD = 'apartment'
PLACE_TOLERANCE_M = 0.05
PLACE_TIMEOUT_S = 3.0
# Let at least three lidar revolutions happen at the new position before the
# caller is allowed to fire an utterance.
SETTLE_S = 0.4
# Under the full trial load (camera, detector, Nav2) a create can take > 3 s;
# the A4 pilot 2026-11-15 lost a barrier placement to a 3 s timeout.
GZ_TIMEOUT_MS = 8000
# Gazebo may still be loading when this node starts; furniture waits that long
# for the world's create service before giving up.
STARTUP_WAIT_S = 90.0
FURNITURE_TIMEOUT_S = 10.0


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def gz_has_service(name):
    try:
        result = subprocess.run(['gz', 'service', '-l'], capture_output=True, text=True,
                                timeout=10.0)
    except subprocess.TimeoutExpired:
        return False
    return '/world/%s/%s' % (WORLD, name) in result.stdout.split()


def gz_service(name, reqtype, reptype, req):
    result = subprocess.run(
        ['gz', 'service', '-s', '/world/%s/%s' % (WORLD, name),
         '--reqtype', reqtype, '--reptype', reptype,
         '--timeout', str(GZ_TIMEOUT_MS), '--req', req],
        capture_output=True, text=True, timeout=GZ_TIMEOUT_MS / 1000.0 + 2.0)
    return 'data: true' in result.stdout, (result.stdout + result.stderr).strip()


class PersonSpawner(Node):
    def __init__(self):
        super().__init__('person_spawner')
        share = get_package_share_directory('medbot_sim')
        with open(os.path.join(share, 'models', 'person', 'model.sdf'),
                  encoding='utf-8') as f:
            self.template = f.read()

        self.gt = {}
        # Reentrant group + a multi-threaded executor: the service callback has
        # to wait for a ground-truth update, and the subscription that delivers
        # it must keep running meanwhile. Spinning from inside the callback
        # instead raises "Executor is already spinning".
        self.group = ReentrantCallbackGroup()
        for model in ('person', 'person_2'):
            self.create_subscription(
                PoseStamped, '/gt/%s_pose' % model,
                lambda m, k=model: self.gt.__setitem__(k, m), 1,
                callback_group=self.group)

        self.create_service(PlacePerson, 'mock/place_person', self.on_place,
                            callback_group=self.group)

        self.layout = None
        self.templates = {}
        try:
            self.layout = furniture.load()
        except (OSError, ValueError) as exc:
            self.get_logger().error('furniture layout unreadable, no furniture: %s' % exc)
        if self.layout is not None:
            # Furniture and the A4 fault props share the machinery; type names
            # are distinct (furniture.load checks it).
            kinds = dict(self.layout['types'])
            kinds.update(self.layout.get('prop_types', {}))
            for kind, spec in kinds.items():
                with open(os.path.join(share, 'models', 'furniture', spec['template']),
                          encoding='utf-8') as f:
                    self.templates[kind] = f.read()
            for name in furniture.entity_names(self.layout):
                self.create_subscription(
                    PoseStamped, '/gt/%s_pose' % name,
                    lambda m, k=name: self.gt.__setitem__(k, m), 1,
                    callback_group=self.group)
            self.create_service(PlaceObject, 'sim/place_object', self.on_place_object,
                                callback_group=self.group)
            self.create_service(Trigger, 'sim/reset_furniture', self.on_reset_furniture,
                                callback_group=self.group)
            self.startup = self.create_timer(1.0, self.spawn_furniture,
                                             callback_group=self.group)

    def on_place(self, req, resp):
        # Remove-then-create is the guaranteed path: set_pose on a static model
        # is version-dependent, and a silent no-op here would corrupt a whole
        # results table without failing anything.
        gz_service('remove', 'gz.msgs.Entity', 'gz.msgs.Boolean',
                   'name: "%s", type: MODEL' % req.name)
        sdf = self.template.replace('name="person"', 'name="%s"' % req.name)
        ok, detail = gz_service(
            'create', 'gz.msgs.EntityFactory', 'gz.msgs.Boolean',
            'sdf: %r, pose: {position: {x: %f, y: %f, z: 0.0}, '
            'orientation: {z: %f, w: %f}}, name: "%s", allow_renaming: false'
            % (sdf, req.x, req.y, math.sin(req.yaw / 2.0), math.cos(req.yaw / 2.0),
               req.name))
        if not ok:
            resp.ok = False
            resp.detail = 'create failed: %s' % detail[:200]
            return resp

        if not self.await_arrival(req):
            resp.ok = False
            resp.detail = 'spawned but ground truth never confirmed the pose'
            return resp

        resp.ok = True
        resp.confirmed = self.gt[req.name].pose
        resp.detail = 'placed'
        return resp

    def missing_assets(self):
        """Fuel asset folders not found on GZ_SIM_RESOURCE_PATH."""
        roots = [p for p in os.environ.get('GZ_SIM_RESOURCE_PATH', '').split(':') if p]
        needed = {spec['asset'] for spec in self.layout['types'].values()}
        return sorted(a for a in needed
                      if not any(os.path.isfile(os.path.join(r, a, 'model.sdf')) for r in roots))

    def spawn_furniture(self):
        """One-shot: put every instance at its default pose once Gazebo is up."""
        self.startup.cancel()
        missing = self.missing_assets()
        if missing:
            self.get_logger().error(
                'Fuel furniture not downloaded (%s): run `make vision-assets`; '
                'the world stays without furniture' % ', '.join(missing))
            return
        deadline = time.monotonic() + STARTUP_WAIT_S
        while not gz_has_service('create'):
            if time.monotonic() > deadline:
                self.get_logger().error('Gazebo create service never appeared, no furniture')
                return
            time.sleep(1.0)
        placed = 0
        names = furniture.entity_names(self.layout)
        for name in names:
            x, y, yaw = furniture.entity(self.layout, name)[0]['pose']
            ok, detail = self.place_furniture(name, x, y, yaw)
            placed += ok
            if not ok:
                self.get_logger().error('furniture %s not placed: %s' % (name, detail))
        self.get_logger().info('furniture and props placed: %d/%d' % (placed, len(names)))

    def place_furniture(self, name, x, y, yaw):
        if name not in furniture.entity_names(self.layout):
            return False, 'unknown furniture instance or prop %r' % name
        inst = furniture.entity(self.layout, name)[0]
        gz_service('remove', 'gz.msgs.Entity', 'gz.msgs.Boolean',
                   'name: "%s", type: MODEL' % name)
        sdf = self.templates[inst['type']].replace('__INSTANCE__', name)
        ok, detail = gz_service(
            'create', 'gz.msgs.EntityFactory', 'gz.msgs.Boolean',
            'sdf: %r, pose: {position: {x: %f, y: %f, z: 0.0}, '
            'orientation: {z: %f, w: %f}}, name: "%s", allow_renaming: false'
            % (sdf, x, y, math.sin(yaw / 2.0), math.cos(yaw / 2.0), name))
        if not ok:
            return False, 'create failed: %s' % detail[:200]
        # The first spawn of a type also loads its mesh in the server.
        if not self.await_pose(name, x, y, timeout=FURNITURE_TIMEOUT_S):
            return False, 'spawned but ground truth never confirmed the pose'
        return True, 'placed'

    def on_place_object(self, req, resp):
        ok, detail = self.place_furniture(req.name, req.x, req.y, req.yaw)
        resp.ok = ok
        resp.detail = detail
        if ok:
            resp.confirmed = self.gt[req.name].pose
        return resp

    def on_reset_furniture(self, req, resp):
        failed = []
        for name in furniture.entity_names(self.layout):
            x, y, yaw = furniture.entity(self.layout, name)[0]['pose']
            pose = self.gt.get(name)
            if pose is not None and math.hypot(pose.pose.position.x - x,
                                               pose.pose.position.y - y) <= PLACE_TOLERANCE_M \
                    and abs(math.remainder(yaw_of(pose.pose.orientation) - yaw,
                                           2.0 * math.pi)) <= 0.05:
                continue
            ok, detail = self.place_furniture(name, x, y, yaw)
            if not ok:
                failed.append('%s: %s' % (name, detail))
        resp.success = not failed
        resp.message = '; '.join(failed) or 'default layout'
        return resp

    def await_arrival(self, req):
        return self.await_pose(req.name, req.x, req.y)

    def await_pose(self, name, x, y, timeout=PLACE_TIMEOUT_S):
        """Block until ground truth agrees, so trials cannot start early.

        Waits on wall time, not the ROS clock: the executor keeps spinning on
        other threads and delivers the pose updates this loop is polling for.
        """
        self.gt.pop(name, None)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            time.sleep(0.05)
            pose = self.gt.get(name)
            if pose is None:
                continue
            dx = pose.pose.position.x - x
            dy = pose.pose.position.y - y
            if math.hypot(dx, dy) <= PLACE_TOLERANCE_M:
                time.sleep(SETTLE_S)
                return True
        return False


def main():
    rclpy.init()
    node = PersonSpawner()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
