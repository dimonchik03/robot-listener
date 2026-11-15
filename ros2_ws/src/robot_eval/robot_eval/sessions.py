"""Runs that go on over several sessions on fresh stacks (scripts/*_series.sh). ROS-free.

A long series restarts the simulation every few dozen episodes (a session
degrades after ~40 min). Every session is a new runner process with --resume,
and the run must stay one experiment: the same trials, every session kept.
"""

SESSION_KEYS = ('created_utc', 'args', 'code_sha256', 'home_map')


def continue_plan(previous, plan):
    """(plan to write, reused) for one more session of a "come here" run.

    previous: the run's scenarios.json so far (None or {} for a new run);
    plan: the plan this session made. The generator checks every person
    placement against the session's own SLAM map, so a fresh stack can yield a
    different list. Once a run has scenarios they stay: every session plans the
    same trials and --resume skips the recorded ones. Each session is listed.
    """
    session = {k: plan[k] for k in SESSION_KEYS if k in plan}
    if previous and previous.get('scenarios'):
        out = dict(previous)
        out['sessions'] = list(previous.get('sessions') or []) + [session]
        return out, True
    out = dict(plan)
    out['sessions'] = [session]
    return out, False


def block_key(record):
    """Trial id without its variant: the paired block of a T1 or T3 trial.

    Works for records written when a trial raised, which carry no 'block'
    field: 'd2.0_b+045_r1_s10_B0' -> 'd2.0_b+045_r1_s10',
    'chair_kitchen_north_r2_V0' -> 'chair_kitchen_north_r2'.
    """
    trial_id = record['trial_id']
    variant = record.get('variant')
    if variant and trial_id.endswith('_' + variant):
        return trial_id[:-len(variant) - 1]
    return trial_id.rsplit('_', 1)[0]
