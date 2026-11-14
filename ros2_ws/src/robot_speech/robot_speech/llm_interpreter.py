"""LLM interpretation of a transcript into the common intent schema (S*, A1).

OpenAI Structured Outputs constrain the reply to SCHEMA; robot_speech.intents
then validates it against the robot's actual state. The model proposes, the
validator decides: a well-formed reply is not yet a correct one.

Reproducibility and cost: every reply is cached under a key made of the model,
the prompt version, the text and the context, so an evaluation can be re-run
offline and two variants always see the same interpretation of the same input.

The client is injected (`client_factory`) so tests run without a network or a
key; the default factory builds the official `openai` client from
OPENAI_API_KEY.
"""

import hashlib
import json
import os
import time
from pathlib import Path

from robot_speech.intents import INTENTS, OBJECT_CLASSES, empty

PROMPT_VERSION = '2026-11-14.1'
# Same default as the user's production pipeline (CallAnalitycsApp); an empty
# OPENAI_MODEL from a blank .env line must not override it.
DEFAULT_MODEL = os.environ.get('OPENAI_MODEL') or 'gpt-5.6-luna'

SCHEMA = {
    'type': 'object',
    'properties': {
        'intent': {'type': 'string', 'enum': list(INTENTS)},
        'location': {'type': ['string', 'null']},
        'object_class': {'type': ['string', 'null'],
                         'enum': list(OBJECT_CLASSES) + [None]},
        'qualifier': {'type': ['string', 'null']},
        'negated': {'type': 'boolean'},
        'clarification_question': {'type': ['string', 'null']},
    },
    'required': ['intent', 'location', 'object_class', 'qualifier', 'negated',
                 'clarification_question'],
    'additionalProperties': False,
}

SYSTEM_PROMPT = """Ти — модуль розуміння команд мобільного робота-кур'єра в квартирі.
Перетвори одну репліку користувача українською на одну структуровану дію.

Дії (intent):
- come_here — під'їхати до людини, яка говорить («до мене», «підійди сюди», «їдь до мене»).
- go_to_location — поїхати до збереженого місця; location — назва саме з переліку відомих місць.
- find_object — знайти предмет і зупинитися поруч; object_class: table (стіл), chair (стілець), sofa (диван), armchair (крісло); qualifier — уточнення (кімната, колір, «той, що біля вікна»).
- remember_location — запам'ятати поточне місце під назвою location.
- forget_location — забути місце location.
- list_locations — перелічити відомі місця.
- stop — негайно зупинитися. cancel — скасувати поточне завдання. retry — спробувати ще раз.
- status — що робот робить. repeat — повторити останню відповідь. where — де робот.
- clarify — команда неоднозначна або неповна: постав одне коротке запитання в clarification_question.
- none — не команда: розмова, подяка, питання не до робота, або дію заперечено.

Правила:
- Якщо дію заперечено («не їдь на кухню»), постав negated=true.
- Якщо назва місця схожа на відоме місце з переліку (інший відмінок, помилка розпізнавання), поверни назву з переліку.
- Якщо названо місце, якого немає в переліку, але це предмет (стіл, стілець, диван, крісло), — find_object.
- Якщо названо невідоме місце і це не предмет — clarify з питанням, що це за місце.
- Не вигадуй місць, предметів і дій, яких немає вище.
- Якщо попереднє запитання робота вказано в контексті, а відповідь людини його уточнює («так, на кухню», «ні, до столу»), поверни уточнену дію.
"""


def context_text(known_locations, state=None, last_question=None):
    lines = ['Відомі місця: ' + (', '.join(known_locations) if known_locations else 'немає')]
    if state:
        lines.append('Стан робота: ' + state)
    if last_question:
        lines.append('Попереднє запитання робота: ' + last_question)
    return '\n'.join(lines)


def default_client_factory():
    from openai import OpenAI  # imported lazily: the module must load without the package
    return OpenAI(api_key=os.environ['OPENAI_API_KEY'])


class LlmInterpreter:
    def __init__(self, model=DEFAULT_MODEL, cache_dir=None, timeout=20.0,
                 client_factory=default_client_factory):
        self.model = model
        self.timeout = float(timeout)
        self.cache_dir = Path(cache_dir) if cache_dir else None
        self.client_factory = client_factory
        self._client = None

    @staticmethod
    def available():
        return bool(os.environ.get('OPENAI_API_KEY'))

    def key(self, text, context):
        payload = json.dumps([self.model, PROMPT_VERSION, text, context], ensure_ascii=False)
        return hashlib.sha256(payload.encode('utf-8')).hexdigest()

    def interpret(self, text, known_locations, state=None, last_question=None):
        """Return (intent, meta). Never raises: failures come back as meta['error']
        with intent 'none', so the caller can fall back or ask the user again."""
        context = context_text(known_locations, state, last_question)
        key = self.key(text, context)
        meta = {'model': self.model, 'prompt_version': PROMPT_VERSION, 'cached': False,
                'latency_s': 0.0, 'error': None}
        cached = self._cache_get(key)
        if cached is not None:
            meta.update(cached=True, latency_s=cached.get('latency_s', 0.0))
            return self._to_intent(cached['reply']), meta
        started = time.monotonic()
        try:
            if self._client is None:
                self._client = self.client_factory()
            response = self._client.chat.completions.create(
                model=self.model,
                messages=[{'role': 'system', 'content': SYSTEM_PROMPT},
                          {'role': 'user', 'content': context + '\n\nРепліка: ' + text}],
                response_format={'type': 'json_schema', 'json_schema': {
                    'name': 'robot_command', 'strict': True, 'schema': SCHEMA}},
                timeout=self.timeout)
            choice = response.choices[0]
            refusal = getattr(choice.message, 'refusal', None)
            if refusal:
                raise ValueError('model_refusal: %s' % refusal)
            if choice.finish_reason not in (None, 'stop'):
                raise ValueError('incomplete_reply: %s' % choice.finish_reason)
            reply = json.loads(choice.message.content)
        except Exception as exc:  # noqa: BLE001 - network, auth, schema: all reported
            meta['latency_s'] = time.monotonic() - started
            meta['error'] = '%s: %s' % (type(exc).__name__, str(exc)[:300])
            return empty('llm'), meta
        meta['latency_s'] = time.monotonic() - started
        self._cache_put(key, {'reply': reply, 'latency_s': meta['latency_s'],
                              'model': self.model, 'text': text})
        return self._to_intent(reply), meta

    @staticmethod
    def _to_intent(reply):
        out = empty('llm')
        for field in ('intent', 'location', 'object_class', 'qualifier', 'negated',
                      'clarification_question'):
            if field in reply:
                out[field] = reply[field]
        out['negated'] = bool(out.get('negated'))
        return out

    def _cache_get(self, key):
        if not self.cache_dir:
            return None
        path = self.cache_dir / (key + '.json')
        if path.is_file():
            try:
                return json.loads(path.read_text(encoding='utf-8'))
            except (OSError, ValueError):
                return None
        return None

    def _cache_put(self, key, value):
        if not self.cache_dir:
            return
        self.cache_dir.mkdir(parents=True, exist_ok=True)
        tmp = self.cache_dir / ('.' + key + '.tmp')
        tmp.write_text(json.dumps(value, ensure_ascii=False), encoding='utf-8')
        tmp.replace(self.cache_dir / (key + '.json'))
