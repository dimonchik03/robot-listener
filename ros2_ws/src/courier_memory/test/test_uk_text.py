"""Ukrainian morphology: every inflected form the courier grammar can produce
must collapse to the same key as the taught nominative.

This test is the reason uk_text exists. Measured on the project image,
rapidfuzz ratio('кухня', 'кухні') = 80.0 - below the documented 85 threshold -
so without stemming the first demo phrase «Віднеси це на кухню» would be
refused against a location taught as «кухня».
"""

from courier_memory.uk_text import stem_key, strip_address, to_accusative

INFLECTIONS = [
    ('кухня', ['кухні', 'кухню', 'кухнею', 'на кухні', 'до кухні', 'це кухня']),
    ('спальня', ['спальні', 'спальню', 'у спальні']),
    ('вітальня', ['вітальні', 'вітальню']),
    ('гараж', ['гаражі', 'гаража', 'в гараж']),
    ('бабусине крісло', ['бабусиного крісла', 'бабусиному кріслі',
                         'до бабусиного крісла']),
]


def test_inflections_collapse_to_the_taught_key():
    for taught, forms in INFLECTIONS:
        want = stem_key(taught)
        for form in forms:
            assert stem_key(form) == want, (form, stem_key(form), want)


def test_distinct_places_stay_distinct():
    keys = [stem_key(name) for name, _ in INFLECTIONS]
    assert len(set(keys)) == len(keys)


def test_vocative_address_is_stripped():
    assert strip_address('Роботе, віднеси це на кухню') == 'віднеси це на кухню'
    assert strip_address('Робот, стоп') == 'стоп'


def test_short_words_are_not_stemmed_away():
    assert stem_key('дім') == 'дім'


def test_accusative_for_spoken_replies():
    assert to_accusative('кухня') == 'кухню'
    assert to_accusative('спальня') == 'спальню'
    assert to_accusative('гараж') == 'гараж'
