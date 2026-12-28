#!/usr/bin/env python3
"""How should the robot send video? Compares separate JPEGs with H.264, using recorded pictures.

  python3 video_test.py ~/runs/run_...        (a recording, or any folder with .jpg files)

1. Encodes the pictures at live speed: data rate and processor use of every encoder that works.
2. Calculates what a viewer would get on good and bad networks. This part is a simulation:
   nothing is sent anywhere and no network setting is read or changed.

It does not use ROS, the camera or the motors. It needs ffmpeg, nothing else.
"""
import argparse
import os
import random
import resource
import shutil
import statistics
import subprocess
import sys
import tempfile
import time
from pathlib import Path

AUD = b'\x00\x00\x00\x01\x09'       # marks the start of every H.264 picture
LOW_DELAY = ['-bf', '0']
ENCODERS = {
    # name: (what it is, ffmpeg options)
    'h264_rkmpp': ('H.264, Orange Pi video chip', []),
    'h264_v4l2m2m': ('H.264, video chip via V4L2', []),
    'libx264': ('H.264, processor', ['-preset', 'ultrafast', '-tune', 'zerolatency', '-threads', '2', *LOW_DELAY]),
}
NETWORKS = [
    # name, Mbit/s, one-way delay ms, jitter ms, stalls per second, stall ms (a lost packet on TCP)
    ('good Wi-Fi', 30, 15, 5, 0.0, 0),
    ('normal', 8, 30, 15, 0.1, 150),
    ('weak', 2, 50, 30, 0.3, 250),
    ('terrible', 0.7, 100, 60, 0.8, 400),
]


def run(command, **options):
    return subprocess.run(command, capture_output=True, text=True, **options)


def ffmpeg(out_options, pictures: bytes, fps: int, out: Path):
    """Encode at live speed. Returns (seconds, processor seconds, error text)."""
    before, started = resource.getrusage(resource.RUSAGE_CHILDREN), time.monotonic()
    with tempfile.TemporaryFile() as source:
        source.write(pictures)
        source.seek(0)
        try:
            done = subprocess.run(['ffmpeg', '-hide_banner', '-loglevel', 'error', '-y', '-re', '-f', 'image2pipe',
                                   '-framerate', str(fps), '-c:v', 'mjpeg', '-i', '-', *out_options, str(out)],
                                  stdin=source, capture_output=True, text=True, timeout=60)
        except subprocess.TimeoutExpired:   # a video chip driver can hang instead of failing
            return 60.0, 0.0, 'no answer for 60 s'
    after = resource.getrusage(resource.RUSAGE_CHILDREN)
    cpu = after.ru_utime + after.ru_stime - before.ru_utime - before.ru_stime
    return time.monotonic() - started, cpu, (done.stderr.strip() or 'failed') if done.returncode else ''


def h264_pictures(data: bytes) -> list:
    """[(bytes, is_keyframe), ...]"""
    parts = [AUD + part for part in data.split(AUD)[1:]]
    keyframe = lambda p: any((p[i + 3] & 31) == 5 for i in find_all(p, b'\x00\x00\x01'))
    return [(len(part), keyframe(part)) for part in parts]


def find_all(data: bytes, what: bytes):
    at = data.find(what)
    while 0 <= at < len(data) - 3:
        yield at
        at = data.find(what, at + 3)


def simulate(sizes, fps, network, seconds=60, seed=1):
    """Send over one TCP-like connection. When it is behind, skip pictures instead of queueing them:
    JPEG can skip any picture; H.264 must then wait for the next keyframe.
    Returns (pictures/s that arrive, median age ms, 95% age ms, longest freeze s)."""
    _name, mbit, delay, jitter, stall_rate, stall_ms = network
    rng = random.Random(seed)
    free_at, ages, arrivals, need_key = 0.0, [], [], False
    for n in range(int(seconds * fps)):
        taken = n / fps
        size, key = sizes[n % len(sizes)]
        if free_at - taken > max(0.1, 1.5 / fps):
            need_key = True
        elif need_key and key:
            need_key = False
        if need_key:
            continue
        start = max(taken, free_at)
        spent = size * 8 / (mbit * 1e6)
        if rng.random() < stall_rate / fps:
            spent += stall_ms / 1000
        free_at = start + spent
        arrive = free_at + (delay + rng.uniform(0, jitter)) / 1000
        arrivals.append(max(arrive, arrivals[-1] if arrivals else 0))
        ages.append((arrivals[-1] - taken) * 1000)
    if len(ages) < 3:
        return 0, 0, 0, seconds
    ages.sort()
    freeze = max(b - a for a, b in zip(arrivals, arrivals[1:]))
    return len(ages) / seconds, statistics.median(ages), ages[int(len(ages) * 0.95)], freeze


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('pictures', type=Path)
    parser.add_argument('--fps', type=int, nargs='+', default=[15, 30])
    parser.add_argument('--seconds', type=int, default=5, help='length of each encoding test')
    parser.add_argument('--kbit', type=int, default=1200, help='H.264 target data rate')
    args = parser.parse_args()
    if not shutil.which('ffmpeg'):
        sys.exit('ffmpeg is missing. On the robot: sudo apt install ffmpeg')
    folder = args.pictures / 'raw' if (args.pictures / 'raw').is_dir() else args.pictures
    files = sorted(folder.glob('*.jpg'))
    if len(files) < 30:
        sys.exit(f'only {len(files)} .jpg files in {folder}, need at least 30')

    listed = run(['ffmpeg', '-hide_banner', '-encoders']).stdout
    print(f'processor cores: {os.cpu_count()}, load: {os.getloadavg()[0]:.1f}')
    print(f'video chip device /dev/mpp_service: {"yes" if Path("/dev/mpp_service").exists() else "no"}')
    if shutil.which('gst-inspect-1.0'):
        found = run(['gst-inspect-1.0', 'mpph264enc']).returncode == 0
        print(f'GStreamer mpph264enc: {"yes" if found else "no"}')
    else:
        print('GStreamer: not installed')

    with tempfile.TemporaryDirectory() as scratch:
        out = Path(scratch) / 'out'
        for fps in args.fps:
            count = fps * args.seconds
            # From the middle of the run, where the robot is driving.
            first = max(0, len(files) // 2 - count // 2)
            chosen = [files[(first + i) % len(files)].read_bytes() for i in range(count)]
            stream = b''.join(chosen)
            seconds, base_cpu, error = ffmpeg(['-f', 'null'], stream, fps, Path('-'))
            if error:
                sys.exit(f'ffmpeg cannot read the pictures: {error}')
            results = {'JPEG as recorded': [(len(picture), True) for picture in chosen]}
            cpu_use = {}
            small = ['-vf', 'scale=480:-2', '-c:v', 'mjpeg', '-q:v', '7', '-f', 'mjpeg']
            _s, cpu, error = ffmpeg(small, stream, fps, out)
            if not error:
                parts = out.read_bytes().split(b'\xff\xd8\xff')[1:]
                results['JPEG 480 wide'] = [(len(part) + 3, True) for part in parts]
                cpu_use['JPEG 480 wide'] = max(0, cpu - base_cpu) / args.seconds
            for name, (label, options) in ENCODERS.items():
                if f' {name} ' not in listed:
                    continue
                command = ['-pix_fmt', 'nv12' if name != 'libx264' else 'yuv420p', '-c:v', name, *options,
                           '-g', str(fps), '-b:v', f'{args.kbit}k', '-maxrate', f'{args.kbit}k',
                           '-bufsize', f'{args.kbit // 2}k', '-bsf:v', 'h264_metadata=aud=insert', '-f', 'h264']
                _s, cpu, error = ffmpeg(command, stream, fps, out)
                if error:
                    print(f'{label}: does not work here: {error.splitlines()[-1][:150]}')
                    continue
                results[label] = h264_pictures(out.read_bytes())
                cpu_use[label] = max(0, cpu - base_cpu) / args.seconds

            print(f'\n=== {fps} pictures a second ===')
            print(f'{"":30}{"Mbit/s":>8}{"for 50":>9}{"processor":>11}')
            for name, sizes in results.items():
                mbit = sum(size for size, _k in sizes) / len(sizes) * fps * 8 / 1e6
                use = f'{100 * cpu_use[name]:.0f}%' if name in cpu_use else '-'
                print(f'{name:30}{mbit:8.1f}{50 * mbit:9.0f}{use:>11}')
            print('processor: 100% = one core. "for 50": Mbit/s the VPS must send to 50 viewers')
            print(f'\n{"simulated network":14}{"":4}{"":30}{"pics/s":>8}{"age ms":>8}{"95% ms":>8}{"freeze s":>10}')
            for network in NETWORKS:
                for name, sizes in results.items():
                    rate, middle, late, freeze = simulate(sizes, fps, network)
                    print(f'{network[0]:18}{name:30}{rate:8.1f}{middle:8.0f}{late:8.0f}{freeze:10.1f}')


if __name__ == '__main__':
    main()
