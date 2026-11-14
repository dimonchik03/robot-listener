"""Ukrainian name normalization for voice-taught locations.

Why this exists: the design docs assume a rapidfuzz ratio >= 85 is enough to
match a spoken location name against a stored one. Measured on this image it is
not. rapidfuzz.fuzz.ratio('кухня', 'кухні') = 80.0, below the threshold - and
that pair is the very first demo phrase, «Віднеси це на кухню» matched against
the taught «кухня». Ukrainian inflects the noun in every case the courier
grammar produces, so case folding alone cannot work.

The fix is to match on a stem, not on the surface form. Fuzzy matching is then
demoted to what it is actually good for: absorbing ASR corruption ('кухня' vs
'кухна'), not morphology.

This is deliberately a suffix stripper and NOT a morphological analyzer. It has
to be right on the closed set of place names the robot is taught, not on
Ukrainian at large, and a 40-line function with a test table is far easier to
defend in a thesis than a dependency on a full morphology engine.
"""

import re
import unicodedata

# Longest-first: 'бабусиного' must lose 'ого', not 'о'.
UK_ENDINGS = (
    'ами', 'ями', 'ові', 'еві', 'ого', 'ому', 'ему', 'ією',
    'ах', 'ях', 'ам', 'ям', 'ою', 'ею', 'ій', 'ий', 'ім', 'им',
    'их', 'ої', 'ів', 'ем', 'ом',
    'і', 'и', 'у', 'ю', 'а', 'я', 'е', 'о',
)

# Never strip a short word down to nothing: 'дім' must stay 'дім'.
MIN_STEM_LEN = 3

# Dropped before stemming; they carry no place identity. The prepositions are
# here as well as in the grammar's slot capture, because a slot that arrives
# with its preposition still attached ('на кухні') must not produce a different
# key from the same place taught without one.
STOPWORDS = frozenset((
    'це', 'оце', 'цей', 'ця', 'те', 'той', 'та',
    'будь', 'ласка', 'мені', 'зараз', 'там', 'тут',
    'на', 'в', 'у', 'до', 'біля', 'коло', 'під', 'над', 'за',
))

_APOSTROPHES = "’ʼ´`'"
_PUNCT_RE = re.compile(r"[^\w'\s]", re.UNICODE)
_WS_RE = re.compile(r'\s+')


def normalize(text):
    """Lowercase, unify apostrophes, strip punctuation, collapse whitespace."""
    text = unicodedata.normalize('NFC', text).lower()
    for ch in _APOSTROPHES:
        text = text.replace(ch, "'")
    text = _PUNCT_RE.sub(' ', text)
    return _WS_RE.sub(' ', text).strip()


def stem(token):
    """Strip one Ukrainian nominal ending, longest match first."""
    for ending in UK_ENDINGS:
        if token.endswith(ending) and len(token) - len(ending) >= MIN_STEM_LEN:
            return token[:-len(ending)]
    return token


def stem_key(phrase):
    """Canonical key for a place name: normalized, stopworded, stemmed.

    «бабусиного крісла» and «бабусине крісло» both collapse to 'бабусин крісл',
    so they match exactly and never reach the fuzzy stage.
    """
    tokens = [t for t in normalize(phrase).split() if t not in STOPWORDS]
    return ' '.join(stem(t) for t in tokens)


def strip_address(text):
    """Drop a leading vocative address to the robot.

    'роботе' stems to 'робот' for free, so the vocative needs no special case.
    """
    tokens = normalize(text).split()
    while tokens and stem(tokens[0]) == 'робот':
        tokens = tokens[1:]
    return ' '.join(tokens)


def to_accusative(name):
    """Crude nominative -> accusative for feminine nouns, for spoken replies.

    Used for «Везу на кухню», «навчіть кухню ще раз», «Не знаю "гараж"».
    Only the feminine -а/-я shift is handled; everything else is left alone,
    which is correct for «гараж», «крісло» and most masculine/neuter names.
    """
    if name.endswith('я'):
        return name[:-1] + 'ю'
    if name.endswith('а'):
        return name[:-1] + 'у'
    return name
