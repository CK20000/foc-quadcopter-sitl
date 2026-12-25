"""A local, content-based preflight marker. Not a safety certificate."""
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent
BUILD = ROOT / 'build'
MARKER = BUILD / 'checked.json'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def identify():
    files = [ROOT/'eeprom.bin', ROOT/'CMakeLists.txt', ROOT/'lab', ROOT/'env.sh']
    files += list(ROOT.glob('*.py'))
    for sub in ('firmware', 'sil', 'sitl', 'tests'):
        files += [p for p in (ROOT/sub).rglob('*') if p.is_file() and '__pycache__' not in p.parts]
    for filename in ('calm.sdf','gusts.sdf','view.sdf','libfoc_quad.so','libfoc_view.so',
                     'reference','reference_flight','test_radio','test_load'):
        files.append(BUILD/filename)
    files += [BUILD/f'bin/foc_sim_{m}.so' for m in range(4)]
    return {str(item.relative_to(ROOT)):digest(item) for item in sorted(files)}


def require_check():
    message = 'Build or preflight data changed. Run: bash lab build && bash lab check'
    try:
        current = identify()
        saved = json.loads(MARKER.read_text())
    except (OSError, ValueError):
        raise SystemExit(message) from None
    if saved != current:
        raise SystemExit(message)
