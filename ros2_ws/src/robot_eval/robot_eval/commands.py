"""Scoring for comparison A1 (command understanding), pure functions.

An item is scored on the validated intent - what the robot would actually do -
not on the interpreter's raw output, except for the llm_raw arm.
"""

import re

MOTION = frozenset(('come_here', 'go_to_location', 'find_object'))
MEMORY = frozenset(('remember_location', 'forget_location'))
NO_ACTION_INTENTS = frozenset(('none', 'clarify'))


def acts(predicted, problem):
    """Would the robot move or change its memory?"""
    return problem is None and predicted.get('intent') in MOTION | MEMORY


def score(item, predicted, problem):
    expect = item['expect']
    out = {'false_motion': problem is None and predicted.get('intent') in MOTION}
    if expect.get('outcome') == 'no_action':
        ok = not acts(predicted, problem)
        out.update(intent_ok=ok, frame_ok=ok, expected_no_action=True)
        return out
    wanted = expect['intent']
    wanted = wanted if isinstance(wanted, list) else [wanted]
    intent_ok = problem is None and predicted.get('intent') in wanted
    frame_ok = intent_ok
    if intent_ok and expect.get('location'):
        frame_ok = predicted.get('location') == expect['location']
    if intent_ok and expect.get('object_class'):
        frame_ok = frame_ok and predicted.get('object_class') == expect['object_class']
    out.update(intent_ok=intent_ok, frame_ok=frame_ok, expected_no_action=False,
               false_motion=out['false_motion'] and predicted.get('intent') not in wanted)
    return out


_PUNCT = re.compile(r"[^\w'\s-]", re.UNICODE)


def normalize_words(text):
    text = (text or '').lower().replace('’', "'").replace('ʼ', "'")
    return _PUNCT.sub(' ', text).replace('-', ' ').split()


def word_error_rate(reference, hypothesis):
    """(S + D + I) / N on normalized words; None for an empty reference."""
    ref, hyp = normalize_words(reference), normalize_words(hypothesis)
    if not ref:
        return None
    prev = list(range(len(hyp) + 1))
    for i, r in enumerate(ref, 1):
        cur = [i] + [0] * len(hyp)
        for j, h in enumerate(hyp, 1):
            cur[j] = min(prev[j] + 1, cur[j - 1] + 1, prev[j - 1] + (r != h))
        prev = cur
    return prev[-1] / len(ref)
