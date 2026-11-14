"""The simulated USER's voice, for running real speech recognition in Gazebo.

In audio mode the mock speaker no longer hands the intent router a ready
string: it produces a waveform, and the transcript has to come back through
WhisperX like it would on hardware. The waveform is either
  - synthesized by Piper in a voice that is NOT the robot's own (the robot
    speaks with speaker 0; the user defaults to speaker 1), or
  - a real recording, when the mock text is 'file:/path/to.wav'.
Synthetic speech is a clean upper bound for recognition, not a WER benchmark:
word error rates for the thesis come from real recordings only
(docs/baseline-comparison-plan.md, section 7).
"""

import hashlib
import os
import subprocess
import sys
import wave
from array import array
from pathlib import Path

FILE_PREFIX = 'file:'


def read_wav(path):
    """(int16 samples, sample_rate) of a mono 16-bit WAV."""
    with wave.open(str(path), 'rb') as w:
        if w.getsampwidth() != 2:
            raise ValueError('expected 16-bit PCM: %s' % path)
        frames = w.readframes(w.getnframes())
        channels, rate = w.getnchannels(), w.getframerate()
    pcm = array('h')
    pcm.frombytes(frames)
    if sys.byteorder == 'big':
        pcm.byteswap()
    if channels > 1:
        pcm = array('h', pcm[::channels])
    return list(pcm), rate


def synthesize(text, model, speaker, cache_dir, timeout=20.0):
    """Piper TTS into a cached WAV; returns its path."""
    cache = Path(cache_dir)
    cache.mkdir(parents=True, exist_ok=True)
    key = hashlib.sha256(('%s|%s|%d' % (model, text, speaker)).encode('utf-8')).hexdigest()
    out = cache / (key + '.wav')
    if out.is_file():
        return out
    tmp = cache / ('.' + key + '.wav')
    proc = subprocess.run(
        [sys.executable, '-m', 'piper', '--model', str(model), '--speaker', str(int(speaker)),
         '--output_file', str(tmp)],
        input=(text + '\n').encode('utf-8'), capture_output=True, timeout=timeout,
        env=dict(os.environ, OMP_NUM_THREADS='1'))
    if proc.returncode != 0 or not tmp.is_file():
        tmp.unlink(missing_ok=True)
        raise RuntimeError('piper failed: %s' % proc.stderr.decode('utf-8', 'replace')[-300:])
    tmp.replace(out)
    return out


def utterance_audio(text, model, speaker, cache_dir):
    """(samples, rate, source) for a mock utterance text."""
    if text.startswith(FILE_PREFIX):
        path = text[len(FILE_PREFIX):]
        samples, rate = read_wav(path)
        return samples, rate, 'recording'
    samples, rate = read_wav(synthesize(text, model, speaker, cache_dir))
    return samples, rate, 'piper'
