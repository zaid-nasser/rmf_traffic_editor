#!/usr/bin/env python3
"""Named map exports and map-local Traffic Editor thumbnails for Linux/Jazzy."""
import argparse
import math
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile

CONF = Path('open-robotics/traffic-editor.conf')
BUILDING = 'reconstruction.building.yaml'


def root_dir(custom):
    if custom:
        return Path(custom).expanduser().resolve()
    if os.environ.get('RMF_MAPS_DIR'):
        return Path(os.environ['RMF_MAPS_DIR']).expanduser().resolve()
    if os.environ.get('WS'):
        return Path(os.environ['WS']).expanduser().resolve() / 'maps'
    for start in (Path.cwd(), Path(__file__).resolve().parent):
        for folder in (start, *start.parents):
            if (folder / 'src/rmf_traffic_editor').is_dir():
                return folder / 'maps'
    return Path.cwd() / 'maps'


def select_map(root, name):
    # Bare names are workspace maps. Paths such as ./office and /tmp/foo
    # are explicit and may live outside the workspace.
    if '/' in name or name.endswith('.building.yaml') or name in ('.', '..'):
        p = Path(name).expanduser().absolute()
    else:
        p = root / name
    if p.is_dir():
        matches = sorted(p.glob('*.building.yaml'))
        if len(matches) != 1:
            raise ValueError(f'Expected one *.building.yaml in {p}, found {len(matches)}. '
                             'Pass the exact YAML path.')
        p = matches[0]
    if not p.is_file() or not p.name.endswith('.building.yaml'):
        raise ValueError(f'No building YAML at {p}. Check rmf-map list or supply its full path.')
    return p


def tool(name):
    exe = shutil.which(name)
    if not exe:
        raise ValueError(f'{name} not found. Source your ROS workspace first.')
    return exe


def prepare_settings(base, temporary, thumbs):
    # Use the actual QSettings key written by this installation. A temporary
    # ASCII symlink avoids quoting arbitrary Unicode paths in the INI file.
    original = base / CONF
    lines = original.read_bytes().splitlines(keepends=True) if original.is_file() else []
    candidates = []
    for i, line in enumerate(lines):
        key, sep, value = line.partition(b'=')
        if not sep or key.lstrip().startswith((b'#', b';')):
            continue
        token = re.sub(rb'[^a-z0-9]', b'', key.lower())
        val = value.strip().strip(b'"').rstrip(b'/')
        named = (b'thumb' in token and any(w in token for w in (b'path', b'dir', b'folder')))
        if named or (val.startswith(b'/') and val.endswith(b'/thumbnails')):
            candidates.append((i, key))
    if len(candidates) != 1:
        raise ValueError(f'Expected one saved thumbnail setting in {original}, found '
                         f'{len(candidates)}. Open traffic-editor normally, set Edit > '
                         'Preferences > Thumbnail Path once to a directory named '
                         'thumbnails, close it normally, then retry. No settings changed.')
    i, key = candidates[0]
    # Temporary directory name comes from mkdtemp in /tmp, not map input.
    link = temporary / 'thumbnails'
    link.symlink_to(thumbs, target_is_directory=True)
    lines[i] = key + b'=' + os.fsencode(link) + b'\n'
    dest = temporary / CONF
    dest.parent.mkdir(parents=True, exist_ok=True)
    dest.write_bytes(b''.join(lines))
    return key.decode(errors='replace')


def open_map(path, check=False):
    thumbs = path.parent / 'thumbnails'
    catalog = thumbs / 'model_list.yaml'
    print('Map:', path, flush=True)
    if not thumbs.exists():
        if check:
            raise ValueError(f'No local thumbnails directory at {thumbs}')
        print('No local thumbnails. Using normal Traffic Editor preferences.', flush=True)
        return subprocess.run([tool('traffic-editor'), str(path)]).returncode
    if not catalog.is_file() or not catalog.stat().st_size:
        raise ValueError(f'Missing or empty {catalog}')
    if not any((thumbs / 'images/cropped').glob('*.png')):
        raise ValueError(f'No thumbnail PNGs under {thumbs}/images/cropped')
    print('Thumbnail catalog:', catalog, flush=True)
    base = Path(os.environ.get('XDG_CONFIG_HOME') or Path.home() / '.config')
    with tempfile.TemporaryDirectory(prefix='rmf-map-', dir='/tmp') as tmp:
        key = prepare_settings(base, Path(tmp), thumbs)
        print(f'Isolated Traffic Editor preference: {key}', flush=True)
        if check:
            print('Path checks passed. No editor started.')
            return 0
        env = dict(os.environ, XDG_CONFIG_HOME=tmp)
        return subprocess.run([tool('traffic-editor'), str(path)], env=env).returncode


def create(root, args):
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9._-]*', args.name) or args.name.endswith('.building.yaml'):
        raise ValueError('Choose a simple map name like lab_2. Use --root for another parent directory.')
    blend = Path(args.blend).expanduser().resolve()
    if not blend.is_file():
        raise ValueError(f'Blender input not found: {blend}')
    if not math.isfinite(args.scale) or args.scale <= 0:
        raise ValueError('--scale must be finite and positive')
    ros2 = tool('ros2')
    dest = root / args.name
    command = [ros2, 'run', 'rmf_building_map_tools', 'blender_to_building_map',
               str(blend), str(dest), '--scale', str(args.scale)]
    # Let the converter choose its own default. Older entry points reject
    # --color-source even though the Blender exporter has a shader default.
    if args.color_source is not None:
        command += ['--color-source', args.color_source]
    if args.blender:
        command += ['--blender', args.blender]
    root.mkdir(parents=True, exist_ok=True)
    try:
        dest.mkdir()
    except FileExistsError:
        raise ValueError(f'{dest} already exists. Use open or choose a new name. Nothing overwritten.')
    print('New export:', dest, flush=True)
    try:
        rc = subprocess.run(command).returncode
        if not rc:
            path = select_map(root, str(dest / BUILDING))
    finally:
        # Only undo the empty directory created by this invocation. Never
        # recursively delete partial exports or touch pre-existing directories.
        try:
            dest.rmdir()
        except OSError:
            pass
    if rc:
        if dest.exists():
            print(f'Export failed. Partial output preserved at {dest}.', file=sys.stderr)
        else:
            print('Export failed before writing files. You can reuse this name.', file=sys.stderr)
        if args.color_source is not None and rc == 2:
            print('Check support with: ros2 run rmf_building_map_tools '
                  'blender_to_building_map --help', file=sys.stderr)
        return rc
    if args.edit:
        return open_map(path)
    print(path)
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', help='maps directory (default: RMF_MAPS_DIR or WS/maps)')
    commands = parser.add_subparsers(dest='command', required=True)
    commands.add_parser('list', help='list named maps')
    for name in ('open', 'check'):
        sub = commands.add_parser(name, help='open a map' if name == 'open' else 'check local thumbnail paths and preferences')
        sub.add_argument('map', help='short name, directory path, or *.building.yaml path')
    new = commands.add_parser('new', help='export into a new named directory')
    new.add_argument('name')
    new.add_argument('blend')
    new.add_argument('--scale', type=float, required=True, help='meters per Blender unit')
    new.add_argument('--color-source', choices=['shader', 'viewport'],
                     help='Override color source when supported (default: converter setting)')
    new.add_argument('--blender')
    new.add_argument('--edit', action='store_true', help='open after successful export')
    args = parser.parse_args()
    root = root_dir(args.root)
    if args.command == 'list':
        print('Map root:', root)
        for p in sorted(root.glob('*/*.building.yaml')):
            print(p.parent.name, ' ', p)
        return 0
    if args.command == 'new':
        return create(root, args)
    return open_map(select_map(root, args.map), check=args.command == 'check')


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (OSError, ValueError) as err:
        sys.exit(f'rmf-map: {err}')
    except KeyboardInterrupt:
        sys.exit(130)
