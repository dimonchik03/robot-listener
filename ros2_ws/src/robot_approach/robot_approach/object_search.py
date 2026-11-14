"""Active search for an object the robot has not seen yet (pure, unit-tested).

Order of viewpoints:
  1. where the robot stands - a full turn on the spot;
  2. the place taught for this object, if any: memory as a prior, since a
     table usually is where it was;
  3. the other taught places, nearest first.
At every viewpoint the robot turns a full circle in SPIN_STEPS legs, so the
69 deg camera sweeps the room; the manager pauses briefly after each leg so the
detector also gets a few frames from a standing camera (pilot 2026-11-14: a
table 1.5 m away was in view for four frames of a non-stop 120 deg turn and
recognised in only one of them). The manager re-queries the object memory after
every leg and between legs, and approaches as soon as the object is known.
Legs are ordinary NavigateToPose goals under the task monitor: same gate,
same watchdogs, same budgets as every other motion.
"""

import math

SPIN_STEPS = 4          # 4 x 90 deg: four standing looks, overlapping 69 deg views
MAX_LEGS = 19           # the first turn (4) + 3 viewpoints x (1 drive + 4 turns)
SAME_PLACE_M = 0.5


class ObjectSearch:
    def __init__(self, places, spin_steps=SPIN_STEPS, max_legs=MAX_LEGS):
        """places: [(name, x, y, yaw)] in priority order, map frame."""
        self.places = list(places)
        self.spin_steps = int(spin_steps)
        self.max_legs = int(max_legs)
        self.legs = 0
        self.spins_left = self.spin_steps
        self.next_place = 0
        self.visited = []

    @property
    def exhausted(self):
        return self.legs >= self.max_legs or (
            self.spins_left == 0 and self.next_place >= len(self.places))

    def next_leg(self, robot_pose):
        """('spin', (x, y, yaw), None) | ('go', (x, y, yaw), name) | None."""
        if self.legs >= self.max_legs:
            return None
        x, y, yaw = robot_pose
        if self.spins_left > 0:
            self.spins_left -= 1
            self.legs += 1
            turn = 2.0 * math.pi / self.spin_steps
            return ('spin', (x, y, math.atan2(math.sin(yaw + turn), math.cos(yaw + turn))), None)
        while self.next_place < len(self.places):
            name, px, py, pyaw = self.places[self.next_place]
            self.next_place += 1
            if math.hypot(px - x, py - y) < SAME_PLACE_M:
                continue   # already looked around here
            self.spins_left = self.spin_steps
            self.legs += 1
            self.visited.append(name)
            return ('go', (px, py, pyaw), name)
        return None


def order_places(places, robot_xy, preferred=None):
    """Taught places for the search: the object's own place first, then nearest.

    places: [(name, x, y, yaw)]; preferred: name of the place taught for the
    object itself (e.g. «стіл»), or None.
    """
    first = [p for p in places if preferred and p[0] == preferred]
    rest = sorted((p for p in places if not (preferred and p[0] == preferred)),
                  key=lambda p: math.hypot(p[1] - robot_xy[0], p[2] - robot_xy[1]))
    return first + rest
