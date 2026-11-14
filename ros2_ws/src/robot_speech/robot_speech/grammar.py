"""Deterministic intent grammar for the frozen Ukrainian phrase set.

Tier 1 of the two-tier router. Every phrase that appears in the defense script
MUST match here, courier commands included: the adversarial review requires that
the cloud is never load-bearing during the demo, and a 1-4 s LLM round trip with
a 10 s tail is exactly what a hotspot handoff produces mid-defense.

Rule ORDER is part of the design, not incidental - it is what disambiguates the
frozen set. «Їдь сюди» must reach come_here and not go_to_location, so rule 6
precedes rule 12; «Роботе, їдь уперед повільно» must reach drive_forward, so
rule 4 precedes rule 12 as well.

Slot spans are extracted here but NOT resolved: the grammar hands a raw span to
courier_memory, which owns normalization, stemming and fuzzy matching. The
grammar knows nothing about Ukrainian morphology; the stemmer knows nothing
about intents.

FROZEN 2026-11-14 as baseline B0 of comparison A1
(docs/baseline-comparison-plan.md): completed with rules for every intent of
the task suite - stop synonyms, object search, approach to a named target -
written from the canonical phrase set only, before any paraphrase test data.
Changing a rule after that date invalidates the comparison.
"""

import re

from courier_memory.uk_text import normalize, strip_address

# (rule_id, pattern, intent, slot_group)
RULES = (
    ('stop', r'\b(стоп|стій|зупинись|зупинися|досить)\b', 'stop', None),
    ('cancel', r'^(скасуй|скасувати)(\s+завдання)?$', 'cancel', None),
    ('retry', r'^(спробуй|спробувати)\s+ще\s+раз$', 'retry', None),
    ('repeat', r'^повтори(\s+повідомлення)?$', 'repeat', None),
    ('open_compartment', r'^(відкрий|відкрити|відчини|відкривай)\b', 'open_compartment', None),
    ('thanks', r'\b(дякую|спасибі|дяка)\b', 'thanks', None),
    ('greeting', r'\b(привіт|вітаю|добр(ий|ого)\s+(день|ранок|вечір))\b', 'greeting', None),
    ('drive_forward', r'\b(їдь|рухайся|рушай)\s+(уперед|вперед|прямо)\b', 'drive_forward', None),
    ('spin_in_place', r'\b(крут(ись|ися)|обертайся|поверн(ись|ися))\b', 'spin_in_place', None),
    ('find_object', r'^(знайди|шукай|пошукай)\s+(?P<slot>.+)$', 'find_object', 'slot'),
    # Before come_here: «Під'їдь до столу» names a target, only «під'їдь» alone
    # (or «до мене») means the speaker.
    ('approach_named', r'\bпід\'?їдь\s+(до|на|в|у)\s+(?!мене\b)(?P<slot>.+)$',
     'go_to_location', 'slot'),
    ('come_here', r'\b(до\s+мене|сюди|підійди|під\'?їдь)\b', 'come_here', None),
    ('come_here_refine', r'^(я\s+)?(тут|отут)$', 'come_here', None),
    ('remember_update', r'\b(онови|перезапиши|заміни)\s+(?P<slot>.+)$', 'remember_location', 'slot'),
    ('remember', r'\b(запам\'?ятай|запиши)\b\s*[:,\-—]*\s*(це\s*[-—]?\s*)?(є\s+)?(?P<slot>.+)$',
     'remember_location', 'slot'),
    ('forget', r'\b(забудь|видали|прибери)\s+(?P<slot>.+)$', 'forget_location', 'slot'),
    ('go_to_courier',
     r'^(?P<verb>віднеси|відвези|занеси|достав|привези|принеси)\s+(?P<cargo>.*?)\s*'
     r'\b(?P<prep>на|в|у|до)\s+(?P<slot>.+)$', 'go_to_location', 'slot'),
    ('go_to_plain',
     r'^(?P<verb>їдь|поїдь|рушай|прямуй|іди)\s+\b(на|в|у|до)\s+(?P<slot>.+)$',
     'go_to_location', 'slot'),
    ('list_locations', r'\b(які локації|що ти знаєш|список локацій)\b', 'list_locations', None),
    ('where', r'\bде ти\b', 'where', None),
    ('status', r'\b(статус|що ти робиш|доповідай)\b', 'status', None),
)

COMPILED = tuple((rid, re.compile(pat), intent, slot) for rid, pat, intent, slot in RULES)

# The bare word «тут» only means something while an approach episode is open;
# otherwise it is just a word.
REFINEMENT_RULES = frozenset(('come_here_refine',))

COURIER_RULES = frozenset(('go_to_courier',))


def parse(text, episode_active=False):
    """Return a dict describing exactly one intent, or None."""
    stripped = strip_address(normalize(text))
    for rule_id, pattern, intent, slot_group in COMPILED:
        m = pattern.search(stripped)
        if not m:
            continue
        if rule_id in REFINEMENT_RULES and not episode_active:
            continue
        out = {
            'rule_id': rule_id,
            'intent': intent,
            'raw_text': text,
            'normalized': stripped,
            'slot_raw': m.group(slot_group) if slot_group else '',
            'courier': rule_id in COURIER_RULES,
            'overwrite': rule_id == 'remember_update',
            'is_refinement': rule_id in REFINEMENT_RULES,
            'tier': 1,
        }
        return out
    return None
