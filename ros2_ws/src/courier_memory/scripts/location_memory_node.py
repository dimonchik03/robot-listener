#!/usr/bin/env python3
"""Voice-taught named locations.

Captures the robot's own map-frame pose when the user says «запам'ятай: це
кухня», so a taught pose is reachable by construction - the robot literally
stood there. Poses are bound to the hash of the map they were taught on and are
withheld when that map changes, because a pose from a different map frame would
send the robot to the wrong room with full confidence.

All matching logic lives in the importable courier_memory package so it can be
unit-tested without a ROS graph; this file is only ROS plumbing.
"""

import os
import sys

import rclpy
import tf2_ros
from rclpy.node import Node

from courier_memory.matcher import RATIO_BACKEND, resolve
from courier_memory.store import BOUND, STALE, VOLATILE, LocationStore
from courier_memory.uk_text import stem_key, to_accusative
from robot_msgs.srv import ForgetLocation, GetLocation, ListLocations, RememberLocation

MAPS_ROOT = os.environ.get('MEDBOT_MAPS_ROOT', '/maps')
MAP_FRAME = 'map'
BASE_FRAME = 'base_link'
TF_TIMEOUT_S = 0.5
# Cheap enough to re-read every few seconds, so a map saved mid-session is
# picked up without restarting the node.
MAP_POLL_S = 5.0


class LocationMemory(Node):
    def __init__(self):
        super().__init__('location_memory')
        self.store = LocationStore(MAPS_ROOT)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.create_service(RememberLocation, 'locations/remember', self.on_remember)
        self.create_service(GetLocation, 'locations/get', self.on_get)
        self.create_service(ListLocations, 'locations/list', self.on_list)
        self.create_service(ForgetLocation, 'locations/forget', self.on_forget)
        self.create_timer(MAP_POLL_S, self.poll_map)

        if RATIO_BACKEND != 'rapidfuzz':
            self.get_logger().warn(
                'rapidfuzz missing, falling back to difflib: the 85 threshold '
                'is only approximately equivalent and should be re-validated')
        self.report_state()

    def report_state(self):
        self.get_logger().info(
            'map_id=%r state=%s locations=%d'
            % (self.store.map_id, self.store.state, len(self.store.locations)))

    def poll_map(self):
        """Pick up a map saved after this node started."""
        if self.store.state == VOLATILE and self.store.locations:
            if self.store.rebind():
                self.get_logger().info('rebound volatile locations onto a saved map')
                self.report_state()

    def current_pose(self):
        """map -> base_link at command time; the robot is standing still."""
        try:
            tf = self.tf_buffer.lookup_transform(
                MAP_FRAME, BASE_FRAME, rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=TF_TIMEOUT_S))
        except tf2_ros.TransformException as exc:
            self.get_logger().warn('TF %s->%s unavailable: %s'
                                   % (MAP_FRAME, BASE_FRAME, exc))
            return None
        return tf

    # -- services ------------------------------------------------------------

    def on_remember(self, req, resp):
        if self.store.state == STALE:
            resp.result = RememberLocation.Response.FAILED
            resp.detail = 'map hash mismatch'
            resp.message = 'Моя карта змінилася. Побудуйте карту знову.'
            return resp

        tf = self.current_pose()
        if tf is None:
            resp.result = RememberLocation.Response.FAILED
            resp.detail = 'no TF map->base_link'
            resp.message = 'Не знаю, де я. Спробуйте пізніше.'
            return resp

        t, q = tf.transform.translation, tf.transform.rotation
        outcome = self.store.remember(
            req.name, (t.x, t.y, t.z), (q.x, q.y, q.z, q.w),
            raw_utterance=req.raw_utterance, overwrite=req.overwrite)

        acc = to_accusative(req.name)
        if outcome == 'exists':
            resp.result = RememberLocation.Response.EXISTS
            resp.message = 'Уже є. Скажіть: онови %s' % acc
        else:
            resp.result = RememberLocation.Response.OK
            resp.message = ('Оновив: %s' % req.name if outcome == 'updated'
                            else 'Запам\'ятав: %s' % req.name)
        resp.stored_name = req.name
        resp.detail = outcome
        self.get_logger().info('remember %r -> %s' % (req.name, outcome))
        return resp

    def on_get(self, req, resp):
        name, score = resolve(req.name, self.store.entries())
        resp.stale = self.store.state == STALE
        if name is None:
            resp.found = False
            resp.match_score = float(score)
            return resp
        # A stale store still resolves the NAME - the dialogue must be able to
        # say which place needs re-teaching - but never hands out the pose.
        resp.found = not resp.stale
        resp.matched_name = name
        resp.match_score = float(score)
        if not resp.stale:
            entry = self.store.locations[name]
            resp.pose.header.frame_id = MAP_FRAME
            resp.pose.header.stamp = self.get_clock().now().to_msg()
            resp.pose.pose.position.x = entry['pose']['x']
            resp.pose.pose.position.y = entry['pose']['y']
            resp.pose.pose.position.z = entry['pose']['z']
            resp.pose.pose.orientation.x = entry['quaternion']['x']
            resp.pose.pose.orientation.y = entry['quaternion']['y']
            resp.pose.pose.orientation.z = entry['quaternion']['z']
            resp.pose.pose.orientation.w = entry['quaternion']['w']
        return resp

    def on_list(self, _req, resp):
        resp.names = sorted(self.store.locations)
        resp.stale = self.store.state == STALE
        resp.map_id = self.store.map_id
        return resp

    def on_forget(self, req, resp):
        name, _score = resolve(req.name, self.store.entries())
        if name is None:
            resp.ok = False
            resp.message = 'Не знаю такого місця.'
            return resp
        self.store.forget(name)
        resp.ok = True
        resp.message = 'Забув: %s' % name
        return resp


def main():
    rclpy.init()
    node = LocationMemory()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
