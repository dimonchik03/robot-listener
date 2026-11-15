"""Table A of the "come here" report: the columns the thesis quotes."""

from robot_eval.report import summarize_variant, system_markdown


def episode(variant, block, success, final_state='ARRIVED', distance=2.0, spl=None,
            false_arrival=False, **extra):
    record = {'trial_id': '%s_%s' % (block, variant), 'variant': variant, 'block': block,
              'scenario_id': block, 'repeat': 0, 'distance': distance,
              'success': success, 'success_at_1': success, 'final_state': final_state,
              'false_arrival': false_arrival, 'n_utterances': 1,
              'spl': spl if spl is not None else (0.8 if success else 0.0),
              'time_to_arrival_s': 10.0 if final_state == 'ARRIVED' else None,
              'path_length_m': 1.5, 'collision': False}
    record.update(extra)
    return record


def test_silent_success_is_the_mirror_of_false_arrival():
    rows = [
        episode('S', 'a', True),                                    # arrived, there
        episode('S', 'b', True, final_state='CANCELED'),           # there, never said so
        episode('S', 'c', False, false_arrival=True),              # said so, not there
        episode('S', 'd', False, final_state='CANCELED'),          # neither
    ]
    s = summarize_variant(rows)
    assert s['success'] == 2
    assert s['silent_success'] == 1
    assert s['false_arrival'] == 1


def test_table_a_lists_skip_reasons_and_spl_by_distance():
    rows = [episode(v, 'd1', True, distance=1.0, spl=0.4) for v in ('B0', 'S', 'ORACLE')]
    rows += [episode(v, 'd2', v != 'B0', distance=2.0, spl=0.9 if v != 'B0' else 0.0,
                     false_arrival=v == 'B0') for v in ('B0', 'S', 'ORACLE')]
    rows += [{'trial_id': 'd3_B0', 'variant': 'B0', 'skipped': True,
              'skip_reason': 'home_not_reached'},
             {'trial_id': 'd3_S', 'variant': 'S', 'skipped': True,
              'skip_reason': 'placement_near_structure'},
             {'trial_id': 'd4_S', 'variant': 'S', 'skipped': True,
              'skip_reason': 'home_not_reached'}]
    text = system_markdown(rows)
    assert 'Успіх без «прибув»' in text
    assert 'home_not_reached — 2' in text
    assert 'placement_near_structure — 1' in text
    assert 'SPL, 1.0 м' in text and 'SPL, 2.0 м' in text
    # B0 row: 1 of 2 succeeded, one false arrival, no silent success.
    b0 = next(line for line in text.splitlines() if line.startswith('| B0'))
    cells = [c.strip() for c in b0.strip('|').split('|')]
    assert cells[1] == '2'
    assert cells[7:10] == ['1', '0', '0']
    # Paired: the false arrival is B0's alone; p-values read "p = x" / "p < 0.001".
    pair = next(line for line in text.splitlines() if line.startswith('| B0 → S'))
    cells = [c.strip() for c in pair.strip('|').split('|')]
    assert cells[1] == '2'
    assert cells[4].startswith('1 / 0, p = ')
    assert 'p = <' not in text
