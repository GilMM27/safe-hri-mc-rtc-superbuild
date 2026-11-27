"""Run the persistent live camera, dense fitter, and Kinova SSM/PFL simulator."""
import argparse
import importlib.util
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
WORKSPACE = ROOT.parent
DATA = ROOT / 'datasets/panoramics-smpl'
PYTHON = Path.home() / '.venvs/panoramics-smpl-live/bin/python'
PANORAMICS = Path.home() / 'repos/PANORAMICS_PRIVATE'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--simulator-only', action='store_true', help='Use an already running producer')
    parser.add_argument('--dry-run', action='store_true', help='Print commands without starting processes')
    parser.add_argument('--headless', action='store_true')
    args = parser.parse_args()
    live = DATA / 'live'
    socket = '/tmp/panoramics_smpl_live_bgr.sock'
    env = dict(os.environ, PYTHONPATH=str(ROOT), SMPLH_CACHE=str(live / 'cache'),
               SMPL_LIVE_PATH=str(live / 'latest.bin'), SMPL_LIVE_STATUS_PATH=str(live / 'simulator-status.json'),
               SMPL_LIVE_TIMEOUT_S='5', SMPL_LIVE_HOLD_FOR_CONTROL='1', SMPLH_CONTACT_MODE='off',
               SMPLH_ROBOT_GROUP='3', SMPLH_DISTANCE_MODE='sch_approx',
               QT_QPA_FONTDIR='/usr/share/fonts/truetype/dejavu',
               MC_MUJOCO_GUI_PUB_URI='ipc:///tmp/panoramics_smpl_ssmpfl_gui_pub.ipc',
               MC_MUJOCO_GUI_REP_URI='ipc:///tmp/panoramics_smpl_ssmpfl_gui_rep.ipc')
    env.pop('SMPL_STATIONARY_ROBOT', None)
    commands = []
    if not args.simulator_only:
        spec = importlib.util.spec_from_file_location('panoramics_launcher', PANORAMICS / 'scripts/panoramics_launcher.py')
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        camera_env = dict(module.insta_gst_env())
        commands.append(('camera', [str(PANORAMICS / 'build/insta360/insta360_streamer'), '--socket', socket], PANORAMICS / 'camera/insta360', camera_env))
        producer = [str(PYTHON), '-m', 'smpl_nlf.live', '--live-shape-fit', str(DATA / 'validation/camera-fit'),
                    '--live-cache', str(live / 'cache'), '--live-placement', str(DATA / 'placement.json'),
                    '--live-packet', str(live / 'latest.bin'), '--panoramics-root', str(PANORAMICS),
                    '--smpl-checkpoint', str(PANORAMICS / 'models/pano2kinematics/nlf/nlf_l_multi_0.3.2.torchscript'),
                    '--smpl-output', '--config', str(PANORAMICS / 'configs/runtime/panoramics_nlf_s.yaml'),
                    '--init-mode', 'so3', '--no-rtosim', '--live', '--shm-socket', socket, '--device', 'cuda:0',
                    '--output-root', str(live / ('recording-' + time.strftime('%Y%m%d-%H%M%S')))]
        if not args.headless:
            producer.append('--display')
        commands.append(('producer', producer, ROOT, env))
    simulator = [str(WORKSPACE / 'install/bin/mc_mujoco'), '--sync', '-f', str(live / 'mc_rtc-ssmpfl.yaml')]
    if args.headless:
        simulator.extend(['--without-visualization', '--without-mc-rtc-gui'])
    commands.append(('simulator', simulator, ROOT, env))
    if args.dry_run:
        import shlex
        for name, command, cwd, child_env in commands:
            print(name + ': ' + shlex.join(command))
        return 0
    processes = []
    logs = []
    def stop(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, stop)
    try:
        for name, command, cwd, child_env in commands:
            log = (live / (name + '.log')).open('w')
            logs.append(log)
            process = subprocess.Popen(command, cwd=cwd, env=child_env, stdout=log,
                                       stderr=subprocess.STDOUT, start_new_session=True)
            processes.append(process)
            print(f'{name}: PID {process.pid}; log: {live / (name + ".log")}', flush=True)
            if name == 'camera':
                deadline = time.monotonic() + 15
                while not Path(socket).exists():
                    if process.poll() is not None or time.monotonic() > deadline:
                        raise RuntimeError('Camera did not start; check camera.log and USB connection')
                    time.sleep(.1)
        print('Hold a T-pose for initialization, then move naturally. Ctrl-C stops all three processes.', flush=True)
        while all(process.poll() is None for process in processes):
            time.sleep(.25)
        return next((process.returncode for process in processes if process.returncode), 0)
    except KeyboardInterrupt:
        return 0
    finally:
        for process in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGTERM)
        for process in processes:
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
        for log in logs:
            log.close()


if __name__ == '__main__':
    sys.exit(main())
