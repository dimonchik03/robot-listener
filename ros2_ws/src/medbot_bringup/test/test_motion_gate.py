from medbot_bringup.motion_gate import MotionGate


def test_dead_manager_cannot_be_revived_by_late_heartbeat():
    gate = MotionGate()
    gate.arm('AUTO', 'a', 0)
    gate.command('AUTO', .2, 0, .1)
    assert gate.output(.2) == (.2, 0)
    gate.heartbeat('a', .6)
    gate.command('AUTO', .2, 0, .6)
    assert gate.output(.6) == (0, 0)
    assert gate.mode == 'STOPPED'


def test_sources_are_exclusive_and_old_commands_cleared():
    gate = MotionGate()
    gate.arm('MANUAL', 'm', 0)
    gate.command('AUTO', .25, .4, .1)
    assert gate.output(.1) == (0, 0)
    gate.command('MANUAL', .1, 0, .1)
    assert gate.output(.2) == (.1, 0)
    gate.arm('AUTO', 'a', .2)
    assert gate.output(.2) == (0, 0)


def test_stop_rejects_queued_commands_and_old_token():
    gate = MotionGate()
    gate.arm('AUTO', 'a', 0)
    gate.stop()
    gate.command('AUTO', .2, 0, .1)
    gate.heartbeat('a', .1)
    assert gate.output(.1) == (0, 0)
    gate.arm('AUTO', 'b', .2)
    gate.heartbeat('a', .6)
    assert gate.output(.8) == (0, 0)


def test_stale_or_nonfinite_commands_never_drive():
    gate = MotionGate()
    gate.arm('AUTO', 'a', 0)
    gate.command('AUTO', .2, 0, 0)
    gate.heartbeat('a', .4)
    assert gate.output(.4) == (0, 0)
    gate.command('AUTO', float('nan'), 0, .4)
    assert gate.mode == 'STOPPED'
