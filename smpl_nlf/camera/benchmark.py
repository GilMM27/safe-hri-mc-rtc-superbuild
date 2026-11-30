"""Benchmark Insta360 stream dimensions and bitrate without editing PANORAMICS."""
import argparse
import json
import os
from pathlib import Path
import re
import signal
import struct
import subprocess
import time
import tempfile

import numpy as np

from .variant import variant
from ..panoramics import load_launcher, use_checkout

CAMERA_SOURCE = Path(__file__).resolve().parent
PROFILES = [
    ('3840-20', 3840, 1920, 20),
    ('3840-10', 3840, 1920, 10),
    ('3840-5', 3840, 1920, 5),
    ('2560-20', 2560, 1280, 20),
    ('2560-10', 2560, 1280, 10),
    ('1920-10', 1920, 960, 10),
]



def q(values):
    return [float(value) for value in np.quantile(values, [.5, .95])] if values else None


def run_profile(profile, source, work, launcher, reader_type, duration, panoramics, sdk, socket):
    name, width, height, bitrate = profile
    folder = work / name
    folder.mkdir(parents=True, exist_ok=True)
    variant_path = folder / 'variant.cpp'
    variant_path.write_text(variant(source, width, height, bitrate))
    build = folder / 'build'
    subprocess.run(['cmake', '-S', str(CAMERA_SOURCE), '-B', str(build),
                    '-DCMAKE_BUILD_TYPE=Release', f'-DINSTA360_SDK_ROOT={sdk}',
                    f'-DSTREAMER_SOURCE={variant_path}'], check=True, stdout=subprocess.DEVNULL)
    subprocess.run(['cmake', '--build', str(build), '-j2'], check=True, stdout=subprocess.DEVNULL)
    binary = build / 'insta360_streamer'
    subprocess.run([str(binary), '--self-test'], check=True, stdout=subprocess.DEVNULL)
    launcher.remove_stale_sockets(socket)
    env = dict(launcher.insta_gst_env(), PANORAMICS_LATENCY_PROBE='1')
    log_path = folder / 'camera.log'
    frames, arrival_ages, decode_ages, sizes = 0, [], [], set()
    with log_path.open('w') as output:
        process = subprocess.Popen([str(binary), '--socket', socket],
                                   cwd=panoramics, env=env,
                                   stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
        reader = None
        try:
            deadline = time.monotonic() + 25
            while not Path(socket).exists() and time.monotonic() < deadline:
                if process.poll() is not None:
                    raise RuntimeError(f'Camera exited before opening the socket: {process.returncode}')
                time.sleep(.1)
            if not Path(socket).exists():
                raise RuntimeError('Camera socket did not appear')
            time.sleep(2)  # Let shmsink publish before shmsrc attaches.
            reader = reader_type(socket, width, height, 30)
            start = time.monotonic()
            while time.monotonic() - start < duration:
                ok, frame = reader.read()
                if not ok:
                    if process.poll() is not None:
                        break
                    continue
                frames += 1
                sizes.add(tuple(frame.shape[:2]))
                marker = frame[0].tobytes()[:24]
                if marker[:8] == b'PANOTIME':
                    arrived, decoded = struct.unpack('dd', marker[8:24])
                    now = time.monotonic()
                    arrival_ages.append(1000 * (now - arrived))
                    decode_ages.append(1000 * (now - decoded))
        finally:
            if reader is not None:
                reader.close()
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGTERM)
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
    text = log_path.read_text()
    stages = [{k: float(v) for k, v in re.findall(r'([a-z_]+)=([0-9.]+)', line)}
              for line in text.splitlines() if line.startswith('[latency]')]
    result = dict(profile=name, width=width, height=height, bitrate_mbps=bitrate,
                  frames=frames, measured_s=duration, fps=frames / duration,
                  marker_frames=len(arrival_ages), dimensions=sorted(map(list, sizes)),
                  arrival_age_ms=q(arrival_ages), decode_age_ms=q(decode_ages),
                  stages_ms={key: q([row[key] for row in stages if key in row])
                             for key in ('encoded_queue_ms', 'decode_convert_ms',
                                         'decoded_wait_ms', 'project_ms', 'pipe_write_ms')},
                  camera_exit=process.returncode, log=str(log_path))
    (folder / 'result.json').write_text(json.dumps(result, indent=2) + '\n')
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--duration', type=float, default=12)
    parser.add_argument('--profiles', nargs='*', choices=[profile[0] for profile in PROFILES])
    parser.add_argument('--panoramics-root', required=True, type=Path)
    parser.add_argument('--insta360-sdk-root', required=True, type=Path)
    args = parser.parse_args()
    args.output = args.output.resolve()
    root = args.panoramics_root.resolve()
    args.output.mkdir(parents=True, exist_ok=True)
    use_checkout(root)
    from pano2kinematics.io.gst_reader import GstShmReader
    launcher = load_launcher(root)
    os.environ.update(launcher.insta_gst_env())
    source = (root / 'camera/insta360/streamer.cpp').read_text()
    results = []
    for profile in PROFILES:
        if args.profiles is not None and profile[0] not in args.profiles:
            continue
        print(f'Benchmarking {profile[0]}...', flush=True)
        try:
            with tempfile.TemporaryDirectory(prefix='snlf-bench-') as ipc:
                result = run_profile(profile, source, args.output, launcher, GstShmReader,
                                     args.duration, root, args.insta360_sdk_root.resolve(),
                                     str(Path(ipc) / 'camera.sock'))
        except Exception as exc:
            result = dict(profile=profile[0], error=f'{type(exc).__name__}: {exc}')
        results.append(result)
        (args.output / 'summary.json').write_text(json.dumps(results, indent=2) + '\n')
        print(result, flush=True)
        time.sleep(8)  # CameraSDK and shmsink need time to release the previous mode.
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
