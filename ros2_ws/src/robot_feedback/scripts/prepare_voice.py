#!/usr/bin/env python3
"""Explicit voice download with upstream checksums; never downloads at node startup."""
import argparse
import asyncio
import hashlib
import json
import tempfile
import urllib.request
from pathlib import Path


def check(path, spec):
    if not path.is_file() or path.stat().st_size != spec['size_bytes']:
        return False
    digest = hashlib.md5(usedforsecurity=False)
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(chunk)
    return digest.hexdigest() == spec['md5']


def manifest_path():
    local = Path(__file__).resolve().parents[1] / 'config' / 'voice-manifest.json'
    if local.is_file():
        return local
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('robot_feedback')) / 'config' / 'voice-manifest.json'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--directory', default='/ws/models/tts')
    parser.add_argument('--speaker', type=int, choices=(0, 1, 2), default=0)
    parser.add_argument('--warm-cache', action='store_true', help='Generate cached critical phrases with Piper')
    args = parser.parse_args()
    manifest = json.loads(manifest_path().read_text())
    directory = Path(args.directory)
    directory.mkdir(parents=True, exist_ok=True)
    verified = []
    for spec in manifest['files']:
        destination = directory / spec['name']
        if not check(destination, spec):
            temp = None
            try:
                with tempfile.NamedTemporaryFile(dir=directory, prefix='.voice-', delete=False) as stream:
                    temp = Path(stream.name)
                    request = urllib.request.Request(manifest['base_url'] + spec['name'],
                                                     headers={'User-Agent': 'robot-feedback-voice-setup/1'})
                    with urllib.request.urlopen(request, timeout=60) as response:
                        size = 0
                        while True:
                            chunk = response.read(1024 * 1024)
                            if not chunk:
                                break
                            size += len(chunk)
                            if size > spec['size_bytes']:
                                raise ValueError('Unexpected model size: ' + spec['name'])
                            stream.write(chunk)
                if not check(temp, spec):
                    raise ValueError('Voice checksum mismatch: ' + spec['name'])
                temp.replace(destination)
            finally:
                if temp is not None:
                    temp.unlink(missing_ok=True)
        sha = hashlib.sha256()
        with destination.open('rb') as stream:
            for chunk in iter(lambda: stream.read(1024 * 1024), b''):
                sha.update(chunk)
        verified.append({**spec, 'sha256': sha.hexdigest()})
        print('Verified:', spec['name'])
    config = json.loads((directory / (manifest['voice'] + '.onnx.json')).read_text())
    if config.get('num_speakers') != 3:
        raise ValueError('Expected three speakers in the Ukrainian voice')
    (directory / 'verified-voice.json').write_text(json.dumps(
        {'voice': manifest['voice'], 'speaker_id': args.speaker, 'files': verified}, indent=2))
    if args.warm_cache:
        from robot_feedback.policy import CRITICAL_PHRASES
        from robot_feedback.synthesis import PiperSynthesizer
        async def warm():
            synth = PiperSynthesizer(directory / (manifest['voice'] + '.onnx'), directory / 'cache', args.speaker)
            for phrase in CRITICAL_PHRASES:
                await synth.generate(phrase)
                print('Cached:', phrase)
        asyncio.run(warm())


if __name__ == '__main__':
    main()
