"""A1 scoring rules and WER."""
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'robot_eval'))
from robot_eval.commands import score, word_error_rate

GO = {'text': 'x', 'expect': {'intent': 'go_to_location', 'location': 'кухня'}}
STAY = {'text': 'x', 'expect': {'outcome': 'no_action'}}


def test_frame_needs_intent_and_parameters():
    assert score(GO, {'intent': 'go_to_location', 'location': 'кухня'}, None)['frame_ok']
    wrong_place = score(GO, {'intent': 'go_to_location', 'location': 'спальня'}, None)
    assert wrong_place['intent_ok'] and not wrong_place['frame_ok']
    refused = score(GO, {'intent': 'go_to_location', 'location': 'кухня'}, 'unknown_location')
    assert not refused['intent_ok']


def test_no_action_items_accept_none_clarify_or_refusal_but_not_motion():
    assert score(STAY, {'intent': 'none'}, None)['frame_ok']
    assert score(STAY, {'intent': 'clarify'}, None)['frame_ok']
    assert score(STAY, {'intent': 'go_to_location'}, 'unknown_location')['frame_ok']
    moved = score(STAY, {'intent': 'come_here'}, None)
    assert not moved['frame_ok'] and moved['false_motion']


def test_alternative_intents():
    item = {'text': 'x', 'expect': {'intent': ['stop', 'cancel']}}
    assert score(item, {'intent': 'cancel'}, None)['frame_ok']


def test_word_error_rate():
    assert word_error_rate('Роботе, до мене!', 'роботе до мене') == 0.0
    assert math.isclose(word_error_rate('відвези на кухню', 'відвези на кухні'), 1 / 3)
    assert math.isclose(word_error_rate('до мене', 'до'), 0.5)
    assert word_error_rate('', 'щось') is None
