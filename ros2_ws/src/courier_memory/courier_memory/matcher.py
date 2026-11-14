"""Resolve a spoken place name to a taught one.

Three stages, in order, and the order is the design:

  1. exact match on the normalized surface form;
  2. exact match on the stem key  -- this is what handles Ukrainian case;
  3. fuzzy match on stem keys, ratio >= 85.

Stage 2 exists because stage 3 alone does not work. Measured on this image,
rapidfuzz.fuzz.ratio('кухня', 'кухні') = 80.0, so a morphology-only difference
falls below the documented threshold and the very first demo phrase would be
refused. With stemming in front, fuzzy is left to do only what it is good at:
absorbing ASR corruption. Below threshold the answer is NOT FOUND - never a
guess - so the dialogue layer can offer to teach the place instead.
"""

from courier_memory.uk_text import normalize, stem_key

# Documented threshold. It applies to stem keys, not surface forms.
FUZZY_MIN_RATIO = 85.0

try:
    from rapidfuzz.fuzz import ratio as _ratio
    RATIO_BACKEND = 'rapidfuzz'
except ImportError:  # pragma: no cover - fallback for a stripped image
    from difflib import SequenceMatcher

    def _ratio(a, b):
        return SequenceMatcher(None, a, b).ratio() * 100.0

    # difflib uses a greedy longest-contiguous-block match instead of an
    # optimal indel distance, so it agrees with rapidfuzz only approximately.
    # If this branch ever activates, FUZZY_MIN_RATIO must be re-validated.
    RATIO_BACKEND = 'difflib'


def resolve(spoken, entries):
    """Return (matched_name, score) or (None, best_score).

    `entries` is a sequence of (name, stem_key) pairs as stored in the YAML.
    """
    spoken_norm = normalize(spoken)
    for name, _key in entries:
        if normalize(name) == spoken_norm:
            return name, 100.0

    spoken_key = stem_key(spoken)
    if spoken_key:
        for name, key in entries:
            if key == spoken_key:
                return name, 100.0

    best_name, best_score = None, 0.0
    for name, key in entries:
        score = _ratio(spoken_key, key)
        if score > best_score:
            best_name, best_score = name, score

    if best_score >= FUZZY_MIN_RATIO:
        return best_name, best_score
    return None, best_score
