"""Piper runs outside the ROS process and is killable on timeout/preemption."""
import asyncio
import hashlib
import math
import os
import struct
import sys
import uuid
import wave
from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class Clip:
    path: Path
    duration: float


def inspect_wav(path):
    with wave.open(str(path), 'rb') as wav:
        if wav.getframerate() <= 0 or wav.getnframes() <= 0:
            raise ValueError('empty_audio')
        duration = wav.getnframes() / wav.getframerate()
        if not 0 < duration <= 30:
            raise ValueError('audio_duration_out_of_bounds')
    return Clip(Path(path), duration)


class PiperSynthesizer:
    def __init__(self, model, cache_dir, speaker=0, timeout=12.0):
        self.model = Path(model)
        self.cache_dir = Path(cache_dir)
        self.speaker = int(speaker)
        self.timeout = float(timeout)
        if self.speaker not in (0, 1, 2):
            raise ValueError('Ukrainian voice speaker must be 0, 1 or 2')

    def health(self):
        return {'model_ready': self.model.is_file() and Path(str(self.model) + '.json').is_file(),
                'speaker_id': self.speaker}

    def _key(self, text, earcon):
        stamps = []
        for path in (self.model, Path(str(self.model) + '.json')):
            if path.exists():
                stat = path.stat()
                stamps.append((stat.st_size, stat.st_mtime_ns))
        return hashlib.sha256(repr((str(self.model), stamps, self.speaker, text, earcon)).encode()).hexdigest()

    async def generate(self, text, earcon=False):
        self.cache_dir.mkdir(parents=True, exist_ok=True)
        output = self.cache_dir / (self._key(text, earcon) + '.wav')
        if output.exists():
            try:
                return inspect_wav(output)
            except (ValueError, wave.Error, EOFError):
                output.unlink(missing_ok=True)
        temp = self.cache_dir / ('.' + uuid.uuid4().hex + '.wav')
        process = None
        try:
            if earcon:
                with wave.open(str(temp), 'wb') as wav:
                    wav.setnchannels(1)
                    wav.setsampwidth(2)
                    wav.setframerate(22050)
                    samples = [int(5000 * math.sin(2 * math.pi * 650 * i / 22050)
                                   * min(1, i / 220, (3307 - i) / 220)) for i in range(3307)]
                    wav.writeframes(struct.pack('<' + 'h' * len(samples), *samples))
            else:
                if not self.health()['model_ready']:
                    raise FileNotFoundError('tts_model_missing')
                process = await asyncio.create_subprocess_exec(
                    sys.executable, '-m', 'piper', '--model', str(self.model),
                    '--speaker', str(self.speaker), '--output_file', str(temp),
                    stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.DEVNULL,
                    stderr=asyncio.subprocess.PIPE,
                    env={**os.environ, 'OMP_NUM_THREADS': '1'})
                _, error = await asyncio.wait_for(process.communicate((text + '\n').encode()), self.timeout)
                if process.returncode != 0:
                    raise RuntimeError('piper_failed: ' + error.decode(errors='replace')[-400:])
            clip = inspect_wav(temp)
            temp.replace(output)
            return Clip(output, clip.duration)
        finally:
            if process is not None and process.returncode is None:
                process.kill()
                await process.communicate()
            temp.unlink(missing_ok=True)
