"""Intent schema, validator, frozen B0 grammar, LLM and STT adapters (offline)."""
import io
import json
import sys
import wave
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'robot_speech'))
sys.path.insert(0, str(ROOT / 'courier_memory'))
from robot_speech.grammar import parse
from robot_speech.intents import from_grammar, object_class_of, qualifier_of, validate
from robot_speech.llm_interpreter import SCHEMA, LlmInterpreter
from robot_speech.stt import ReplicateWhisperX, segments_text, wav_bytes

KNOWN = ['кухня', 'спальня']


# -- frozen grammar (B0) -------------------------------------------------------

def test_b0_grammar_covers_every_intent_of_the_suite():
    cases = {
        'Роботе, до мене!': 'come_here',
        'Зупинись': 'stop',
        'Знайди стіл': 'find_object',
        "Під'їдь до столу": 'go_to_location',
        'Відвези ліки на кухню': 'go_to_location',
        "Запам'ятай: це кухня": 'remember_location',
    }
    for text, intent in cases.items():
        assert from_grammar(parse(text))['intent'] == intent, text


def test_b0_grammar_keeps_its_known_weaknesses():
    # Recorded on purpose: these are what comparison A1 measures.
    assert from_grammar(parse('Не їдь сюди'))['intent'] == 'come_here'
    assert from_grammar(parse('Мені треба, щоб ти поїхав на кухню'))['intent'] == 'none'


# -- validator -------------------------------------------------------------------

def test_validator_resolves_inflected_locations_to_stored_names():
    intent, problem = validate(dict(from_grammar(parse('Відвези на кухню'))), KNOWN)
    assert problem is None and intent['location'] == 'кухня'


def test_validator_never_lets_an_unknown_place_through():
    intent, problem = validate({'intent': 'go_to_location', 'location': 'гараж',
                                'negated': False, 'source': 'llm'}, KNOWN)
    assert problem == 'unknown_location'


def test_validator_turns_a_named_object_into_a_search():
    intent, problem = validate({'intent': 'go_to_location', 'location': 'столу',
                                'negated': False, 'source': 'llm'}, KNOWN)
    assert problem is None and intent['intent'] == 'find_object'
    assert intent['object_class'] == 'table'


def test_negated_actions_do_nothing():
    intent, problem = validate({'intent': 'go_to_location', 'location': 'кухня',
                                'negated': True, 'source': 'llm'}, KNOWN)
    assert problem is None and intent['intent'] == 'none'


def test_unknown_intent_is_rejected():
    assert validate({'intent': 'fly', 'source': 'llm'}, KNOWN)[1] == 'unknown_intent'


def test_object_vocabulary():
    assert object_class_of('до дивана') == 'sofa'
    assert object_class_of('стільця біля вікна') == 'chair'
    assert object_class_of('кухні') is None


# -- LLM adapter -------------------------------------------------------------------

class FakeCompletions:
    def __init__(self, reply, finish='stop'):
        self.reply, self.finish, self.calls = reply, finish, []

    def create(self, **kwargs):
        self.calls.append(kwargs)
        message = SimpleNamespace(content=json.dumps(self.reply), refusal=None)
        return SimpleNamespace(choices=[SimpleNamespace(message=message,
                                                        finish_reason=self.finish)])


def fake_factory(completions):
    return lambda: SimpleNamespace(chat=SimpleNamespace(completions=completions))


REPLY = {'intent': 'go_to_location', 'location': 'кухня', 'object_class': None,
         'qualifier': None, 'negated': False, 'clarification_question': None}


def test_llm_reply_maps_to_the_common_schema_and_is_cached(tmp_path):
    completions = FakeCompletions(REPLY)
    llm = LlmInterpreter(model='m', cache_dir=tmp_path, client_factory=fake_factory(completions))
    intent, meta = llm.interpret('Мені треба на кухню', KNOWN)
    assert intent['intent'] == 'go_to_location' and intent['source'] == 'llm'
    assert meta['error'] is None and not meta['cached']
    request = completions.calls[0]
    assert request['response_format']['json_schema']['strict'] is True
    assert 'кухня' in request['messages'][1]['content']
    _again, meta2 = llm.interpret('Мені треба на кухню', KNOWN)
    assert meta2['cached'] and len(completions.calls) == 1


def test_llm_failures_are_reported_not_raised(tmp_path):
    llm = LlmInterpreter(model='m', cache_dir=tmp_path,
                         client_factory=fake_factory(FakeCompletions(REPLY, finish='length')))
    intent, meta = llm.interpret('щось', KNOWN)
    assert intent['intent'] == 'none' and 'incomplete_reply' in meta['error']


def test_schema_is_strict_and_closed():
    assert SCHEMA['additionalProperties'] is False
    assert set(SCHEMA['required']) == set(SCHEMA['properties'])


# -- STT adapter -------------------------------------------------------------------

def test_wav_bytes_roundtrip():
    data = wav_bytes([0, 1000, -1000, 32767], 16000)
    with wave.open(io.BytesIO(data)) as w:
        assert w.getframerate() == 16000 and w.getnframes() == 4


def test_segments_text_joins_whisperx_segments():
    out = {'segments': [{'text': ' Роботе,'}, {'text': 'до мене! '}]}
    assert segments_text(out) == 'Роботе, до мене!'
    assert segments_text(json.dumps(out)) == 'Роботе, до мене!'


def test_replicate_flow_polls_until_done_and_caches(tmp_path):
    calls = []

    def transport(method, url, headers, body, timeout):
        calls.append((method, url))
        if method == 'POST':
            sent = json.loads(body)
            assert sent['input']['language'] == 'uk'
            assert sent['input']['audio_file'].startswith('data:audio/wav;base64,')
            return 201, {'id': 'p1', 'status': 'processing', 'urls': {'get': 'U'}}
        return 200, {'id': 'p1', 'status': 'succeeded', 'metrics': {'predict_time': 0.7},
                     'output': {'segments': [{'text': 'Відвези на кухню'}]}}

    stt = ReplicateWhisperX(token='t', poll_s=0.0, cache_dir=tmp_path, transport=transport)
    text, meta = stt.transcribe(wav_bytes([0] * 1600, 16000))
    assert text == 'Відвези на кухню' and meta['error'] is None
    assert [m for m, _u in calls] == ['POST', 'GET']
    text2, meta2 = stt.transcribe(wav_bytes([0] * 1600, 16000))
    assert meta2['cached'] and len(calls) == 2


def test_replicate_without_token_is_a_reported_error():
    text, meta = ReplicateWhisperX(token='').transcribe(b'RIFF')
    assert text == '' and 'REPLICATE_API_TOKEN' in meta['error']


def test_http_transport_names_its_client(monkeypatch):
    # Cloudflare in front of api.replicate.com rejects the default
    # "Python-urllib/3.x" agent with HTTP 403, error code 1010 (seen 2026-11-28).
    import robot_speech.stt as stt_module
    seen = {}

    class Response:
        status = 201

        def __enter__(self):
            return self

        def __exit__(self, *exc):
            return False

        def read(self):
            return b'{"id": "p1", "status": "starting"}'

    def fake_urlopen(request, timeout):
        seen['agent'] = request.get_header('User-agent')
        seen['auth'] = request.get_header('Authorization')
        return Response()

    monkeypatch.setattr(stt_module.urllib.request, 'urlopen', fake_urlopen)
    status, payload = stt_module.urllib_transport(
        'POST', stt_module.API_URL, {'Authorization': 'Bearer t'}, b'{}', 5)
    assert status == 201 and payload['status'] == 'starting'
    assert seen['agent'] == stt_module.USER_AGENT and 'urllib' not in seen['agent'].lower()
    assert seen['auth'] == 'Bearer t'


def test_grammar_qualifier_drops_the_object_word():
    assert qualifier_of('стілець на кухні') == 'на кухні'
    assert qualifier_of('стільця на кухні') == 'на кухні'
    assert qualifier_of('стіл') is None
    out = from_grammar(parse('Знайди стілець у вітальні'))
    assert out['intent'] == 'find_object' and out['object_class'] == 'chair'
    assert out['qualifier'] == 'у вітальні'
