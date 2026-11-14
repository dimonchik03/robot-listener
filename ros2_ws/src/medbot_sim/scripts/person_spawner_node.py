#!/usr/bin/env python3
"""Spawn and reposition the person model between evaluation trials.

Spawned at runtime rather than baked into the world, because the evaluation
sweep needs dozens of poses per session and the defense demo needs the person
to appear only in scene 3.

Talks to Gazebo through the `gz service` CLI rather than the ros_gz service
bridge. Both were checked on this image; the CLI is the one that is certain to
work, it ships with ros-gz, and the whole harness is blocked on this single
capability - so it gets the dependable path, not the elegant one.

IMPORTANT: only the person is ever moved. Teleporting the ROBOT would break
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

from robot_msgs.srv import PlacePerson

WORLD = 'apartment'
PLACE_TOLERANCE_M = 0.05
PLACE_TIMEOUT_S = 3.0
# Let at least three lidar revolutions happen at the new position before the
# caller is allowed to fire an utterance.
SETTLE_S = 0.4
GZ_TIMEOUT_MS = 3000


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

    def await_arrival(self, req):
        """Block until ground truth agrees, so trials cannot start early.

        Waits on wall time, not the ROS clock: the executor keeps spinning on
        other threads and delivers the pose updates this loop is polling for.
        """
        self.gt.pop(req.name, None)
        deadline = time.monotonic() + PLACE_TIMEOUT_S
        while time.monotonic() < deadline:
            time.sleep(0.05)
            pose = self.gt.get(req.name)
            if pose is None:
                continue
            dx = pose.pose.position.x - req.x
            dy = pose.pose.position.y - req.y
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
