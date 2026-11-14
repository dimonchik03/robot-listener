import asyncio
import hashlib
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot_feedback.synthesis import PiperSynthesizer, inspect_wav


class SynthesisTests(unittest.IsolatedAsyncioTestCase):
    async def test_earcon_is_valid_wav_and_uses_cache_without_model(self):
        with tempfile.TemporaryDirectory() as tmp:
            synth = PiperSynthesizer(Path(tmp) / 'missing.onnx', Path(tmp) / 'cache')
            clip = await synth.generate('', earcon=True)
            self.assertAlmostEqual(clip.duration, .15, places=2)
            stamp = clip.path.stat().st_mtime_ns
            again = await synth.generate('', earcon=True)
            self.assertEqual(clip.path, again.path)
            self.assertEqual(stamp, again.path.stat().st_mtime_ns)

    async def test_missing_model_is_fast_explicit_failure(self):
        with tempfile.TemporaryDirectory() as tmp:
            synth = PiperSynthesizer(Path(tmp) / 'missing.onnx', Path(tmp) / 'cache')
            with self.assertRaisesRegex(FileNotFoundError, 'tts_model_missing'):
                await synth.generate('Привіт')

    async def test_synthesis_timeout_kills_child_and_removes_partial_file(self):
        class Process:
            returncode = None
            killed = False
            async def communicate(self, data=None):
                if self.killed:
                    return b'', b''
                await asyncio.sleep(30)
            def kill(self):
                self.killed = True
                self.returncode = -9
        with tempfile.TemporaryDirectory() as tmp:
            model = Path(tmp) / 'voice.onnx'
            model.write_bytes(b'x')
            Path(str(model) + '.json').write_text('{}')
            synth = PiperSynthesizer(model, Path(tmp) / 'cache', timeout=.01)
            child = Process()
            async def spawn(*args, **kwargs):
                return child
            with patch('asyncio.create_subprocess_exec', spawn):
                with self.assertRaises(asyncio.TimeoutError):
                    await synth.generate('Привіт')
            self.assertTrue(child.killed)
            self.assertEqual(list((Path(tmp) / 'cache').iterdir()), [])

    def test_manifest_pins_all_downloaded_files(self):
        root = Path(__file__).resolve().parents[1]
        manifest = json.loads((root / 'config/voice-manifest.json').read_text())
        self.assertEqual(set(manifest['speaker_ids'].values()), {0, 1, 2})
        self.assertEqual(len(manifest['files']), 3)
        for entry in manifest['files']:
            self.assertEqual(len(entry['md5']), 32)
            self.assertGreater(entry['size_bytes'], 0)

    def test_download_checksum_detects_corrupt_or_truncated_files(self):
        path = Path(__file__).resolve().parents[1] / 'scripts/prepare_voice.py'
        spec = importlib.util.spec_from_file_location('prepare_voice', path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        expected = {'size_bytes': 3, 'md5': hashlib.md5(b'abc').hexdigest()}
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / 'voice'
            p.write_bytes(b'abc')
            self.assertTrue(module.check(p, expected))
            p.write_bytes(b'xyz')
            self.assertFalse(module.check(p, expected))
            p.write_bytes(b'a')
            self.assertFalse(module.check(p, expected))


if __name__ == '__main__':
    unittest.main()
