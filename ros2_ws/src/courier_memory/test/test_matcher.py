"""Resolution must never guess: below threshold the answer is NOT FOUND, so the
dialogue layer can offer to teach the place instead."""

from courier_memory.matcher import FUZZY_MIN_RATIO, resolve
from courier_memory.uk_text import stem_key

TAUGHT = [(n, stem_key(n)) for n in ('кухня', 'бабусине крісло', 'спальня')]


def test_exact_and_inflected_forms_resolve():
    for spoken, want in [('кухня', 'кухня'), ('на кухні', 'кухня'),
                         ('кухню', 'кухня'), ('спальні', 'спальня'),
                         ('бабусиного крісла', 'бабусине крісло')]:
        assert resolve(spoken, TAUGHT)[0] == want


def test_asr_corruption_is_absorbed():
    assert resolve('кухна', TAUGHT)[0] == 'кухня'


def test_untaught_place_is_refused_not_guessed():
    # «Віднеси це в гараж» is the documented negative test: polite refusal,
    # zero motion. A guess here would drive the robot to the wrong room.
    name, score = resolve('гараж', TAUGHT)
    assert name is None
    assert score < FUZZY_MIN_RATIO


def test_empty_store_refuses():
    assert resolve('кухня', [])[0] is None
