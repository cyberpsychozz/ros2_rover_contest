#!/usr/bin/env python3
"""Create config files with random secrets. Never overwrites an existing file.

  python make_config.py                              -> config.local.json (Mac only)
  python make_config.py --public https://ros.gehrman.me
        -> config.vps.json    (for the relay: passcode + robot token)
        -> config.robot.json  (for the robot: robot token + address, no passcode)
"""
import argparse
import json
import os
import secrets
from pathlib import Path

HERE = Path(__file__).resolve().parent


def write_private(path: Path, data: dict) -> None:
    # O_EXCL: fail if the file exists. 0o600: only this user can read it.
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    with os.fdopen(fd, 'w', encoding='utf-8') as f:
        json.dump(data, f, indent=2)
    print(f'created {path}')


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--public', default='', help='public https address, e.g. https://ros.gehrman.me')
    parser.add_argument('--dir', type=Path, default=HERE)
    parser.add_argument('--passcode', default='', help='viewer passcode, at least 8 characters (default: random)')
    args = parser.parse_args()
    if args.passcode and len(args.passcode) < 8:
        parser.error('--passcode needs at least 8 characters')
    passcode, token = args.passcode or secrets.token_hex(5), secrets.token_urlsafe(32)
    origin = args.public.rstrip('/')
    if origin:
        if not origin.startswith('https://'):
            parser.error('--public must start with https://')
        names = [args.dir / 'config.vps.json', args.dir / 'config.robot.json']
    else:
        names = [args.dir / 'config.local.json']
    for name in names:
        if name.exists():
            parser.error(f'{name} already exists; delete it first if you want new secrets')
    if origin:
        relay_url = 'wss://' + origin.removeprefix('https://') + '/robot'
        write_private(names[0], {'viewer_passcode': passcode, 'robot_token': token, 'public_origin': origin})
        write_private(names[1], {'robot_token': token, 'relay_url': relay_url})
    else:
        write_private(names[0], {'viewer_passcode': passcode, 'robot_token': token, 'public_origin': '',
                                 'relay_url': 'ws://127.0.0.1:8088/robot'})
    print('The passcode is "viewer_passcode" in the first file.')


if __name__ == '__main__':
    main()
