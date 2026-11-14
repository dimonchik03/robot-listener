"""SLAM input without people: only beams that end on a person are removed."""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from medbot_sim.people_mask import mask_people

N = 400
INC = 2.0 * math.pi / N
RMAX = 8.0


def scan_with(ranges_by_angle_deg, default=4.0):
    ranges = [default] * N
    for deg, r in ranges_by_angle_deg.items():
        i = int(round((math.radians(deg) + math.pi) / INC))
        ranges[i] = r
    return ranges


def test_beams_on_a_person_are_dropped_out_of_band():
    ranges = scan_with({0: 2.0, 1: 2.0, 90: 2.0})
    out, n = mask_people(ranges, -math.pi, INC, RMAX, (0.0, 0.0, 0.0), [(2.05, 0.0)])
    assert n == 2
    i0 = int(round(math.pi / INC))
    assert out[i0] == RMAX + 1.0
    # The same range in another direction is a wall, not the person.
    assert out[int(round((math.pi / 2 + math.pi) / INC))] == 2.0


def test_wall_behind_a_person_is_kept():
    ranges = scan_with({})            # everything at 4 m: a wall
    out, n = mask_people(ranges, -math.pi, INC, RMAX, (0.0, 0.0, 0.0), [(2.0, 0.0)])
    assert n == 0 and out == ranges


def test_lidar_pose_and_heading_are_applied():
    # Robot at (1, 1) facing +y; a person 1.5 m straight ahead of it.
    ranges = scan_with({0: 1.5})
    out, n = mask_people(ranges, -math.pi, INC, RMAX, (1.0, 1.0, math.pi / 2), [(1.0, 2.5)])
    assert n == 1


def test_no_people_is_a_pass_through():
    ranges = scan_with({0: 1.0})
    assert mask_people(ranges, -math.pi, INC, RMAX, (0.0, 0.0, 0.0), []) == (ranges, 0)
