"""Speech-to-text through WhisperX on Replicate, for short robot commands.

Same model and input convention as the user's production pipeline
(~/project/CallAnalitycsApp, practice report section 3.1):
victor-upmeet/whisperx with language="uk". Alignment is switched off: the
robot keeps the sample-accurate utterance bounds from its own audio front end
and needs only the text of the phrase.

Standard library HTTP only (no extra dependency in the image). A command of a
few seconds at 16 kHz is well under the size Replicate accepts inline, so the
audio travels as a data URL instead of a separate upload.

Every result is cached by (model, language, audio hash): re-running an
evaluation costs nothing and returns byte-identical transcripts for every
variant (docs/baseline-comparison-plan.md, A1).
"""

import base64
import hashlib
import io
import json
import os
import sys
import time
from array import array
import urllib.error
import urllib.request
import wave
from pathlib import Path

API_URL = 'https://api.replicate.com/v1/predictions'
DEFAULT_MODEL = os.environ.get('REPLICATE_WHISPER_MODEL') or (
    'victor-upmeet/whisperx:655845d6190ef70573c669245f245892cd039df4b880a1e3a65852c09252f5cc')
TERMINAL = ('succeeded', 'failed', 'canceled')
MAX_INLINE_BYTES = 1_000_000
# Cloudflare in front of api.replicate.com answers the default "Python-urllib/3.x"
# client with HTTP 403 "error code: 1010", so every request names its client.
USER_AGENT = 'robot-listener-stt/1.0'


def wav_bytes(samples, sample_rate):
    """int16 mono samples -> WAV file bytes."""
    pcm = array('h', (int(s) for s in samples))
    if sys.byteorder == 'big':
        pcm.byteswap()          # WAV is little-endian
    buf = io.BytesIO()
    with wave.open(buf, 'wb') as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(int(sample_rate))
        w.writeframes(pcm.tobytes())
    return buf.getvalue()


def segments_text(output):
    """Join WhisperX segments; tolerate a plain string output."""
    if isinstance(output, str):
        try:
            output = json.loads(output)
        except ValueError:
            return output.strip()
    if isinstance(output, dict):
        parts = [str(seg.get('text', '')).strip() for seg in output.get('segments', [])]
        return ' '.join(p for p in parts if p)
    return ''


def urllib_transport(method, url, headers, body, timeout):
    headers = {**headers, 'User-Agent': USER_AGENT}
    request = urllib.request.Request(url, data=body, headers=headers, method=method)
    try:
        with urllib.request.urlopen(request, timeout=timeout) as response:
            return response.status, json.loads(response.read().decode('utf-8'))
    except urllib.error.HTTPError as exc:
        detail = exc.read().decode('utf-8', 'replace')[:500]
        return exc.code, {'detail': detail}


class ReplicateWhisperX:
    def __init__(self, token=None, model=DEFAULT_MODEL, language='uk', timeout=90.0,
                 poll_s=0.5, cache_dir=None, transport=urllib_transport):
        self.token = token if token is not None else os.environ.get('REPLICATE_API_TOKEN', '')
        self.model = model
        self.version = model.split(':')[-1]
        self.language = language
        self.timeout = float(timeout)
        self.poll_s = float(poll_s)
        self.cache_dir = Path(cache_dir) if cache_dir else None
        self.transport = transport

    def available(self):
        return bool(self.token)

    def key(self, audio):
        h = hashlib.sha256()
        h.update(('%s|%s|' % (self.model, self.language)).encode())
        h.update(audio)
        return h.hexdigest()

    def transcribe(self, audio):
        """WAV bytes -> (text, meta). Never raises; errors land in meta['error']."""
        meta = {'model': self.model, 'cached': False, 'latency_s': 0.0, 'error': None,
                'predict_time_s': None}
        key = self.key(audio)
        cached = self._cache_get(key)
        if cached is not None:
            meta.update(cached=True, latency_s=cached.get('latency_s', 0.0),
                        predict_time_s=cached.get('predict_time_s'))
            return cached['text'], meta
        if not self.token:
            meta['error'] = 'REPLICATE_API_TOKEN is not set'
            return '', meta
        if len(audio) > MAX_INLINE_BYTES:
            meta['error'] = 'audio too long for an inline command (%d bytes)' % len(audio)
            return '', meta
        started = time.monotonic()
        headers = {'Authorization': 'Bearer ' + self.token,
                   'Content-Type': 'application/json', 'Prefer': 'wait=60'}
        body = json.dumps({'version': self.version, 'input': {
            'audio_file': 'data:audio/wav;base64,' + base64.b64encode(audio).decode('ascii'),
            'language': self.language, 'align_output': False}}).encode('utf-8')
        try:
            status, prediction = self.transport('POST', API_URL, headers, body, self.timeout)
            if status >= 400:
                raise RuntimeError('HTTP %d: %s' % (status, prediction.get('detail', '')))
            deadline = started + self.timeout
            while prediction.get('status') not in TERMINAL:
                if time.monotonic() > deadline:
                    raise TimeoutError('prediction did not finish in %.0f s' % self.timeout)
                time.sleep(self.poll_s)
                url = prediction.get('urls', {}).get('get') or '%s/%s' % (API_URL, prediction['id'])
                status, prediction = self.transport('GET', url, {'Authorization': 'Bearer ' + self.token},
                                                    None, self.timeout)
                if status >= 400:
                    raise RuntimeError('HTTP %d while polling' % status)
            if prediction['status'] != 'succeeded':
                raise RuntimeError('prediction %s: %s' % (prediction['status'],
                                                          str(prediction.get('error'))[:300]))
            text = segments_text(prediction.get('output'))
        except Exception as exc:  # noqa: BLE001
            meta['latency_s'] = time.monotonic() - started
            meta['error'] = '%s: %s' % (type(exc).__name__, exc)
            return '', meta
        meta['latency_s'] = time.monotonic() - started
        meta['predict_time_s'] = (prediction.get('metrics') or {}).get('predict_time')
        self._cache_put(key, {'text': text, 'latency_s': meta['latency_s'],
                              'predict_time_s': meta['predict_time_s'], 'model': self.model})
        return text, meta

    def _cache_get(self, key):
        if not self.cache_dir:
            return None
        path = self.cache_dir / (key + '.json')
        try:
            return json.loads(path.read_text(encoding='utf-8')) if path.is_file() else None
        except (OSError, ValueError):
            return None

    def _cache_put(self, key, value):
        if not self.cache_dir:
            return
        self.cache_dir.mkdir(parents=True, exist_ok=True)
        tmp = self.cache_dir / ('.' + key + '.tmp')
        tmp.write_text(json.dumps(value, ensure_ascii=False), encoding='utf-8')
        tmp.replace(self.cache_dir / (key + '.json'))
