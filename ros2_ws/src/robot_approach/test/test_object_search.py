"""Object search legs, approach goals and the monitor's search lifecycle."""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot_approach.goals import (COST_LETHAL, Grid, disc_free, object_goal_candidates,
                                  pick_object_goal, polygon_distance, sees_object)
from robot_approach.object_search import ObjectSearch, order_places
from robot_approach.task_monitor import TaskMonitor

TABLE = [(2.0, 1.0), (2.8, 1.0), (2.8, 2.4), (2.0, 2.4)]


def test_search_turns_first_then_visits_places_and_turns_again():
    s = ObjectSearch([('стіл', 3.0, 0.0, 0.0), ('кухня', 0.2, 0.0, 1.0)], spin_steps=3)
    legs = [s.next_leg((0.0, 0.0, 0.0)) for _ in range(3)]
    assert [leg[0] for leg in legs] == ['spin'] * 3
    assert math.isclose(legs[0][1][2], 2 * math.pi / 3)
    go = s.next_leg((0.0, 0.0, 0.0))
    assert go[0] == 'go' and go[2] == 'стіл'
    assert [s.next_leg((3.0, 0.0, 0.0))[0] for _ in range(3)] == ['spin'] * 3
    assert s.next_leg((3.0, 0.0, 0.0))[2] == 'кухня'


def test_search_skips_a_place_the_robot_already_stands_at():
    s = ObjectSearch([('тут', 0.1, 0.1, 0.0)], spin_steps=1)
    assert s.next_leg((0.0, 0.0, 0.0))[0] == 'spin'
    assert s.next_leg((0.0, 0.0, 0.0)) is None and s.exhausted


def test_search_respects_its_leg_budget():
    s = ObjectSearch([('a', 5.0, 0.0, 0.0)], spin_steps=3, max_legs=2)
    assert s.next_leg((0, 0, 0)) and s.next_leg((0, 0, 0))
    assert s.next_leg((0, 0, 0)) is None


def test_order_places_puts_the_objects_own_place_first():
    places = [('кухня', 5.0, 0.0, 0.0), ('вітальня', 1.0, 0.0, 0.0), ('стіл', 9.0, 0.0, 0.0)]
    names = [p[0] for p in order_places(places, (0.0, 0.0), 'стіл')]
    assert names == ['стіл', 'вітальня', 'кухня']


def test_object_goal_sits_at_the_standoff_facing_the_edge():
    goal = pick_object_goal(TABLE, (0.0, 1.7), None)
    gx, gy, yaw, standoff = goal
    assert standoff == 0.35
    assert abs(polygon_distance(gx, gy, TABLE) - 0.35) <= 0.025
    assert gx < 2.0 and abs(math.atan2(math.sin(yaw), math.cos(yaw))) < 0.2


def test_object_goal_goes_round_a_blocked_side():
    # 0.05 m grid, origin (0, 0); everything west of the table is lethal.
    res, w, h = 0.05, 80, 80
    data = [0] * (w * h)
    for row in range(h):
        for col in range(w):
            if col * res < 1.9:
                data[row * w + col] = COST_LETHAL
    grid = Grid(data, w, h, res, 0.0, 0.0)
    gx, gy, _yaw, _s = pick_object_goal(TABLE, (0.0, 1.7), grid)
    assert gx >= 1.9


def test_object_goal_none_when_boxed_in():
    grid = Grid([COST_LETHAL] * 6400, 80, 80, 0.05, 0.0, 0.0)
    assert pick_object_goal(TABLE, (0.0, 1.7), grid) is None


def wall_grid(x0, x1, y_from=0.0):
    """0.05 m grid, origin (0, 0), 4 x 4 m: a lethal wall x0 <= x < x1, y >= y_from."""
    res, w, h = 0.05, 80, 80
    data = [0] * (w * h)
    for row in range(h):
        for col in range(w):
            x, y = (col + 0.5) * res, (row + 0.5) * res
            if x0 <= x < x1 and y >= y_from:
                data[row * w + col] = COST_LETHAL
    return Grid(data, w, h, res, 0.0, 0.0)


def test_sees_object_stops_at_walls_but_not_at_the_object_itself():
    grid = wall_grid(1.15, 1.25)
    assert not sees_object(grid, 1.02, 1.6, 1.37, 1.6)      # through the wall
    assert sees_object(grid, 1.60, 1.18, 1.60, 1.53)        # same side as the object
    on_object = wall_grid(1.37, 1.91)                       # the object's own cells
    assert sees_object(on_object, 1.02, 1.6, 1.37, 1.6)
    assert sees_object(None, 0.0, 0.0, 1.0, 1.0)


def test_object_goal_never_behind_the_wall_next_to_the_object():
    # The kitchen chair of T3: 0.12 m east of a wall, the robot west of it,
    # the door in the south (y < 0.5). West ring points are free but see
    # nothing but the wall; t3_full1 taught the baseline's point there.
    chair = [(1.37, 1.53), (1.91, 1.53), (1.91, 1.96), (1.37, 1.96)]
    grid = wall_grid(1.15, 1.25, y_from=0.5)
    gx, gy, _yaw, _s = pick_object_goal(chair, (0.35, 1.55), grid)
    assert gx > 1.25
    without_check = [c for c in object_goal_candidates(chair, 0.35)
                     if disc_free(grid, c[0], c[1])[0] and c[0] < 1.15]
    assert without_check                                    # the trap exists


class Clock:
    def __init__(self):
        self.sim, self.wall = 0.0, 100.0


def settle(m, clock):
    for _ in range(6):
        m.on_odometry(0.0, 0.0, 0.0, 0.0, 0.0)
        m.tick()
        clock.wall += 0.1


def start_leg(m, mode='search'):
    assert m.target(m.task_id, m.attempt_id, 'pose', mode)
    serial = m.nav_serial
    m.goal_response(serial, True)
    m.arm_response(serial, True)
    return serial


def test_search_leg_success_returns_to_locating_and_looks_again():
    clock = Clock()
    m = TaskMonitor(lambda: clock.sim, lambda: clock.wall)
    assert m.begin_intent('find table')
    m.take_effects()
    serial = start_leg(m)
    events = [e['event'] for e in m.take_effects() if e['kind'] == 'event']
    assert events[-1]['reason'] == 'search_started'
    m.result(serial, True)
    settle(m, clock)
    effects = m.take_effects()
    assert m.state == 'LOCATING'
    assert any(e['kind'] == 'locate' and e['payload'] == 'find table' for e in effects)
    assert not any(e['kind'] == 'event' and e['event']['kind'] == 'arrived' for e in effects)
    serial = start_leg(m)
    events = [e['event'] for e in m.take_effects() if e['kind'] == 'event']
    assert events[-1]['reason'] == 'search_leg'


def test_failed_search_leg_does_not_ask_the_user():
    clock = Clock()
    m = TaskMonitor(lambda: clock.sim, lambda: clock.wall)
    m.begin_intent('find table')
    serial = start_leg(m)
    m.result(serial, False, 'unreachable viewpoint')
    settle(m, clock)
    assert m.state == 'LOCATING'


def test_relocate_interrupts_only_a_search_leg():
    clock = Clock()
    m = TaskMonitor(lambda: clock.sim, lambda: clock.wall)
    m.begin_intent('find table')
    start_leg(m)
    assert m.relocate('object_seen')
    assert m.state == 'STOPPING'
    # The cancelled goal reports back; then the confirmed stop re-locates.
    m.result(m.nav_serial, False, 'canceled')
    settle(m, clock)
    assert m.state == 'LOCATING'
    start_leg(m, mode='object')
    assert not m.relocate('object_seen')


def test_object_goal_success_is_an_arrival():
    clock = Clock()
    m = TaskMonitor(lambda: clock.sim, lambda: clock.wall)
    m.begin_intent('find table')
    serial = start_leg(m, mode='object')
    m.result(serial, True)
    m.verify_arrival(True)
    settle(m, clock)
    assert m.state == 'ARRIVED'
