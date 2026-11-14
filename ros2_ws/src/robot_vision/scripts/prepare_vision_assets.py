#!/usr/bin/env python3
"""Explicit download of the vision assets, checked by sha256; nodes never download.

- YOLOX ONNX weights  -> /ws/models/detector/<name>.onnx
- Gazebo Fuel furniture archives (medbot_sim/config/furniture.yaml)
                      -> /ws/models/fuel/<asset>/ (model.sdf, meshes, textures)

Runs from the source tree, so it works before the workspace is built:
    make vision-assets
"""
import argparse
import hashlib
import shutil
import sys
import tempfile
import urllib.request
import zipfile
from pathlib import Path

import yaml

USER_AGENT = 'robot-vision-asset-setup/1'
MARKER = '.sha256'


def sha256_of(path):
    digest = hashlib.sha256()
    with open(path, 'rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(chunk)
    return digest.hexdigest()


def config(package, name):
    here = Path(__file__).resolve().parents[2] / package / 'config' / name
    if here.is_file():
        return here
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory(package)) / 'config' / name


def download(url, directory, max_bytes):
    request = urllib.request.Request(url, headers={'User-Agent': USER_AGENT})
    with tempfile.NamedTemporaryFile(dir=directory, prefix='.dl-', delete=False) as stream:
        temp = Path(stream.name)
        try:
            with urllib.request.urlopen(request, timeout=120) as response:
                size = 0
                while True:
                    chunk = response.read(1024 * 1024)
                    if not chunk:
                        break
                    size += len(chunk)
                    if size > max_bytes:
                        raise ValueError('larger than expected: %s' % url)
                    stream.write(chunk)
        except BaseException:
            temp.unlink(missing_ok=True)
            raise
    return temp


def safe_extract(archive, target):
    """Unzip into target, refusing members that would land outside it."""
    target = target.resolve()
    with zipfile.ZipFile(archive) as zf:
        for member in zf.infolist():
            dest = (target / member.filename).resolve()
            if target != dest and target not in dest.parents:
                raise ValueError('unsafe path in archive: %s' % member.filename)
        zf.extractall(target)


def fetch_detector(models_dir, only):
    spec = yaml.safe_load(config('robot_vision', 'vision-assets.yaml').read_text())
    out = models_dir / 'detector'
    out.mkdir(parents=True, exist_ok=True)
    for name, item in spec['detector'].items():
        if only and name not in only:
            continue
        dest = out / ('%s.onnx' % name)
        if dest.is_file() and sha256_of(dest) == item['sha256']:
            print('ok      %s' % dest)
            continue
        temp = download(item['url'], out, item['size_bytes'])
        if sha256_of(temp) != item['sha256']:
            temp.unlink()
            raise ValueError('checksum mismatch: %s' % name)
        temp.replace(dest)
        print('fetched %s' % dest)


def fetch_fuel(models_dir):
    layout = yaml.safe_load(config('medbot_sim', 'furniture.yaml').read_text())
    out = models_dir / 'fuel'
    out.mkdir(parents=True, exist_ok=True)
    for name, item in layout['assets'].items():
        dest = out / name
        marker = dest / MARKER
        if marker.is_file() and marker.read_text().strip() == item['sha256'] \
                and (dest / 'model.sdf').is_file():
            print('ok      %s' % dest)
            continue
        temp = download(item['url'], out, 64 * 1024 * 1024)
        try:
            if sha256_of(temp) != item['sha256']:
                raise ValueError('checksum mismatch: %s (Fuel archive changed? '
                                 'check the model page and update furniture.yaml)' % name)
            staging = Path(tempfile.mkdtemp(dir=out, prefix='.%s-' % name))
            safe_extract(temp, staging)
            (staging / MARKER).write_text(item['sha256'] + '\n')
            if dest.exists():
                shutil.rmtree(dest)
            staging.replace(dest)
        finally:
            temp.unlink(missing_ok=True)
        print('fetched %s' % dest)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--models-dir', default='/ws/models')
    parser.add_argument('--detector', nargs='*', default=None,
                        help='only these detector weights (default: all)')
    parser.add_argument('--skip-fuel', action='store_true')
    args = parser.parse_args()
    models_dir = Path(args.models_dir)
    fetch_detector(models_dir, set(args.detector or ()))
    if not args.skip_fuel:
        fetch_fuel(models_dir)
    return 0


if __name__ == '__main__':
    sys.exit(main())
