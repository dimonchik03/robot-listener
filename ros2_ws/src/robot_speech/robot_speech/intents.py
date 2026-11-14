"""One intent schema for both interpreters, and the validator that guards it.

The fixed grammar (baseline B0) and the LLM interpreter (S*) must produce the
SAME structure, so comparison A1 changes only how the text is understood
(docs/baseline-comparison-plan.md). Downstream nodes never see which one ran,
except through the `source` field kept for the evaluation log.

The validator is the boundary between language and action: an interpreter may
propose anything, but only intents from INTENTS, locations that resolve
against the taught list and object classes from OBJECT_CLASSES reach the robot.
The LLM can therefore never invent a place or a capability.
"""

from courier_memory.matcher import resolve
from courier_memory.uk_text import normalize, stem_key

INTENTS = (
    'come_here',          # approach the speaker (acoustic grounding)
    'go_to_location',     # drive to a taught, named place
    'find_object',        # find an object class and stop next to it (RGB-D)
    'remember_location',  # teach the current pose under a name
    'forget_location',
    'list_locations',
    'stop',
    'cancel',
    'retry',
    'status',
    'repeat',
    'where',
    'clarify',            # a request that needs a question back before acting
    'none',               # not a command: chatter, negation, thanks
)
ACTIONS = frozenset(('come_here', 'go_to_location', 'find_object', 'remember_location',
                     'forget_location'))

# Object vocabulary of the demonstration scene; class ids follow COCO where it
# has one (chair, couch, dining table), so a real detector maps 1:1.
# The suffix stemmer does not model vowel alternation (стіл/столу,
# стілець/стільця), so both alternants are listed; their stems cover every case.
OBJECT_CLASSES = {
    'table': ('стіл', 'стола', 'столик'),
    'chair': ('стілець', 'стільця', 'табурет'),
    'sofa': ('диван',),
    'armchair': ('крісло',),
}
OBJECT_STEMS = {stem_key(word): cls for cls, words in OBJECT_CLASSES.items() for word in words}

# Grammar rule -> common intent. Rules outside the task suite (motion
# primitives, the medical-scope compartment, small talk) map to 'none'.
GRAMMAR_INTENTS = {
    'stop': 'stop', 'cancel': 'cancel', 'retry': 'retry', 'repeat': 'repeat',
    'status': 'status', 'where': 'where', 'list_locations': 'list_locations',
    'come_here': 'come_here', 'go_to_location': 'go_to_location',
    'find_object': 'find_object', 'remember_location': 'remember_location',
    'forget_location': 'forget_location',
}


def empty(source):
    return {'intent': 'none', 'location': None, 'object_class': None, 'qualifier': None,
            'negated': False, 'clarification_question': None, 'source': source}


def object_class_of(phrase):
    """Object class named in a phrase ('до столу' -> 'table'), or None."""
    if not phrase:
        return None
    for token in normalize(phrase).split():
        cls = OBJECT_STEMS.get(stem_key(token))
        if cls:
            return cls
    return None


def from_grammar(result):
    """Map a robot_speech.grammar.parse() result onto the common schema."""
    out = empty('grammar')
    if result is None:
        return out
    intent = GRAMMAR_INTENTS.get(result['intent'], 'none')
    out['intent'] = intent
    slot = (result.get('slot_raw') or '').strip() or None
    if intent in ('go_to_location', 'remember_location', 'forget_location'):
        out['location'] = slot
    elif intent == 'find_object':
        out['object_class'] = object_class_of(slot)
        out['qualifier'] = qualifier_of(slot)
    return out


def qualifier_of(phrase):
    """The words of an object phrase other than the object itself.

    «стілець на кухні» -> «на кухні»; «стіл» -> None. The grammar captures the
    whole slot; the manager needs only the part that narrows the choice.
    """
    if not phrase:
        return None
    rest = [w for w in normalize(phrase).split() if OBJECT_STEMS.get(stem_key(w)) is None]
    return ' '.join(rest) or None


def validate(intent, known_locations):
    """Return (intent, problem). `problem` is None when the intent may act.

    known_locations: names as stored by courier_memory. The returned intent is
    a copy with the location replaced by the stored name it resolved to.
    """
    out = dict(intent)
    kind = out.get('intent')
    if kind not in INTENTS:
        out.update(empty(out.get('source', '?')))
        return out, 'unknown_intent'
    if out.get('negated') and kind in ACTIONS:
        # "Не їдь на кухню" names a place but asks for nothing.
        out['intent'] = 'none'
        return out, None
    if kind == 'clarify' and not (out.get('clarification_question') or '').strip():
        out['clarification_question'] = 'Уточніть, будь ласка, що потрібно зробити.'
    if kind == 'go_to_location':
        spoken = (out.get('location') or '').strip()
        if not spoken:
            return out, 'missing_location'
        entries = [(name, stem_key(name)) for name in known_locations]
        name, _score = resolve(spoken, entries)
        if name is None:
            cls = object_class_of(spoken)
            if cls:
                # A named object that is not a taught place: search for it.
                out.update(intent='find_object', object_class=cls, location=None)
                return out, None
            return out, 'unknown_location'
        out['location'] = name
    if kind == 'find_object' and out.get('object_class') not in OBJECT_CLASSES:
        return out, 'unknown_object'
    if kind in ('remember_location', 'forget_location') and not (out.get('location') or '').strip():
        return out, 'missing_location'
    if kind == 'forget_location':
        # Forgetting addresses a stored entry: «забудь вітальню» -> «вітальня».
        name, _score = resolve(out['location'], [(n, stem_key(n)) for n in known_locations])
        if name is None:
            return out, 'unknown_location'
        out['location'] = name
    return out, None
