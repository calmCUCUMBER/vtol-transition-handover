"""Read-only environment check. No simulator is started."""
from pathlib import Path
import argparse
import hashlib
import json
import os
import shutil
import sys


def external_paths():
    if not os.environ.get('CH3_PX4_ROOT'):
        raise SystemExit('Set CH3_PX4_ROOT to the study project containing PX4-Autopilot/.')
    root = Path(os.environ['CH3_PX4_ROOT']).expanduser().resolve()

    def override(name, default):
        raw = os.environ.get(name)
        return Path(raw).expanduser().resolve() if raw else default

    px4 = root / 'PX4-Autopilot'
    build = override('CH3_PX4_BUILD', px4 / 'build_spiral')
    return {
        'px4': build / 'bin/px4',
        'build': build,
        'standard': px4 / 'src/modules/vtol_att_control/standard.cpp',
        'model': px4 / 'Tools/simulation/gz/models/standard_vtol/model.sdf',
        'generator': override('CH3_WORLD_GENERATOR', root / 'scripts/generate_wind_qualification_world.py'),
        'template': override('CH3_WORLD_TEMPLATE', root / 'ros2_ws/src/ca_lsc_transition/worlds/nominal_empty.sdf'),
        'messages': override('PX4_MSG_PREFIX', root / 'ros2_ws/install_ca/px4_msgs'),
    }


def check(strict):
    paths = external_paths()
    checksums = json.loads(Path(__file__).with_name('external_sha256.json').read_text())
    failed = False
    for key, wanted in checksums.items():
        f = paths[key]
        if not f.is_file():
            print(key, 'MISSING', f)
            failed = True
            continue
        actual = hashlib.sha256(f.read_bytes()).hexdigest()
        if actual == wanted:
            print(key, 'SHA256 OK')
        else:
            print(key, 'DIFFERENT SHA256:', actual, file=sys.stderr)
            failed |= strict
    for f in (
        paths['build'] / 'etc/init.d-posix/rcS',
        paths['messages'] / 'local/lib/python3.10/dist-packages/px4_msgs/msg/_differential_pressure.py',
        Path('/opt/ros/humble/setup.bash'),
    ):
        if not f.is_file():
            failed = True
            print('MISSING', f, file=sys.stderr)
    if not os.access(paths['px4'], os.X_OK):
        print('px4 is not executable', file=sys.stderr)
        failed = True
    for app in ('MicroXRCEAgent', 'gz'):
        if not shutil.which(app):
            print(app, 'not on PATH', file=sys.stderr)
            failed = True
    return int(failed)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--strict', action='store_true', help='fail on differences from the original hashes')
    raise SystemExit(check(parser.parse_args().strict))
