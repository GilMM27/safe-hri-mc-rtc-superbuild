"""Run the persistent live camera, dense fitter, and Kinova SSM/PFL simulator."""
import argparse
import json
import os
from pathlib import Path
import hashlib
import shutil
import signal
import tempfile
import xml.etree.ElementTree as ET
import statistics
import subprocess
import sys
import time
from uuid import uuid4

RESOURCES = Path(__file__).resolve().parent
CONFIG = RESOURCES / 'config'
CAMERA_CONFIG = RESOURCES / 'camera/panoramics_nlf_s_2560.yaml'


LOCAL_PATH_OPTIONS = ('panoramics_root', 'fit', 'cache', 'placement',
                      'smpl_checkpoint', 'camera_config', 'run_root', 'producer_python', 'smpl_topology')


def stage_live_cache(source, cache, fit, placement):
    """Prepare and validate the private live cache before any child can open it."""
    from .live import cache_identity
    from .scene import set_camera_marker

    shutil.copytree(source, cache)
    mesh = ET.parse(cache / 'human.xml')
    for element in mesh.findall('./asset/mesh'):
        if Path(element.get('file', '')).name == 'surface.obj':
            element.set('file', 'surface.obj')
    mesh.write(cache / 'human.xml')
    set_camera_marker(cache / 'human.xml', json.loads(placement.read_text()))
    cache_identity(fit, cache)


def apply_local_config(parser, args):
    config_home = Path(os.environ.get('XDG_CONFIG_HOME') or Path.home() / '.config')
    path = (args.config or config_home / 'smpl-nlf/live.yaml').expanduser().resolve()
    if args.config or path.exists():
        import yaml

        try:
            settings = yaml.safe_load(path.read_text())
        except (OSError, yaml.YAMLError) as error:
            parser.error(f'Cannot read live config {path}: {error}')
        if not isinstance(settings, dict):
            parser.error(f'Expected a mapping in live config {path}')
        for key, value in settings.items():
            if key not in LOCAL_PATH_OPTIONS or not isinstance(value, str) or not value.strip():
                parser.error(f'Expected a supported nonempty path for {key!r} in {path}')
            if getattr(args, key) is None:
                setattr(args, key, (path.parent / Path(value).expanduser()).absolute())
    args.placement = args.placement or CONFIG / 'kinova_camera_placement.example.json'
    args.camera_config = args.camera_config or CAMERA_CONFIG
    if args.run_dir is None:
        state_home = Path(os.environ.get('XDG_STATE_HOME') or Path.home() / '.local/state')
        run_root = args.run_root or state_home / 'smpl-nlf/runs'
        args.run_dir = run_root / f'{time.strftime("%Y%m%d-%H%M%S")}-{uuid4().hex[:12]}'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--simulator-only', action='store_true', help='Use an already running producer')
    mode.add_argument('--producer-only', action='store_true', help='Run the camera and publish poses without MuJoCo')
    parser.add_argument('--dry-run', action='store_true', help='Print commands without starting processes')
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--simulator-headless', action='store_true',
                        help='Keep the Panoramics viewer but disable simulator visualization')
    parser.add_argument('--max-frames', type=int, help='Stop after this many processed frames')
    parser.add_argument('--init-mode', choices=('so3', 'legacy'), default='so3',
                        help='Camera initialization method (default: so3)')
    parser.add_argument('--resume-initialization', type=Path,
                        help='Reuse an accepted SO(3) manifest from this camera setup')
    parser.add_argument('--placement', type=Path,
                        help='Camera pose relative to Kinova (default: tabletop example)')
    parser.add_argument('--prefix', type=Path)
    parser.add_argument('--config', type=Path, help='Local launch configuration YAML')
    parser.add_argument('--run-dir', type=Path, help='Use this new directory for the run')
    parser.add_argument('--run-root', type=Path, help='Parent directory for automatic runs')
    parser.add_argument('--cache', type=Path)
    parser.add_argument('--fit', type=Path)
    transport = parser.add_mutually_exclusive_group()
    transport.add_argument('--topic', help='ROS 2 pose topic shared with the producer')
    transport.add_argument('--packet', type=Path, help='Local replay packet for simulator-only mode')
    parser.add_argument('--panoramics-root', type=Path)
    parser.add_argument('--smpl-checkpoint', type=Path)
    parser.add_argument('--smpl-topology', type=Path, help='Trusted local SMPL model pickle providing mesh faces')
    parser.add_argument('--camera-config', type=Path)
    parser.add_argument('--producer-python', type=Path, help='Python interpreter with PANORAMICS dependencies')
    args = parser.parse_args()
    if args.init_mode == 'legacy' and args.resume_initialization is not None:
        parser.error('--resume-initialization requires --init-mode so3')
    apply_local_config(parser, args)
    binary = args.prefix.resolve() / 'bin' if args.prefix else None
    simulator_path = binary / 'mc_mujoco' if binary else shutil.which('mc_mujoco')
    camera_path = binary / 'insta360_streamer' if binary else shutil.which('insta360_streamer')
    if not args.producer_only and (not simulator_path or not Path(simulator_path).is_file()):
        parser.error('mc_mujoco is required in --prefix/bin or PATH')
    if not args.producer_only and args.packet is None:
        prefix = args.prefix.resolve() if args.prefix else Path(simulator_path).resolve().parent.parent
        plugin_patterns = ('lib*/mc_plugins*/SMPLNLF.so', 'lib*/*/mc_plugins*/SMPLNLF.so')
        if not any(path.is_file() for pattern in plugin_patterns for path in prefix.glob(pattern)):
            parser.error(f'SMPLNLF plugin is missing from {prefix}. Use the launcher from the ROS live build.')
    if args.simulator_only and args.cache is None:
        parser.error('--simulator-only requires --cache')
    if args.cache:
        for name in ('human.xml', 'smplh_cache.bin'):
            if not (args.cache / name).is_file():
                parser.error(f'Missing live cache file: {args.cache / name}')
    if args.simulator_only:
        if args.packet and not args.packet.is_file():
            parser.error('--packet must be an existing file')
        if not (args.cache / 'live_identity.txt').is_file():
            parser.error('--simulator-only requires the producer cache with live_identity.txt')
    else:
        if args.packet:
            parser.error('--packet is for --simulator-only')
        if not camera_path or not Path(camera_path).is_file():
            parser.error('insta360_streamer is required in --prefix/bin or PATH')
        if not args.panoramics_root:
            parser.error('Set panoramics_root in the live config or pass --panoramics-root')
        if bool(args.fit) != bool(args.cache):
            parser.error('Provide both --fit and --cache for a custom body')
        generic = args.fit is None
        if generic and (args.smpl_topology is None or not args.smpl_topology.is_file()):
            parser.error('Provide --smpl-topology with a trusted local SMPL topology for the generic body')
        root = args.panoramics_root.resolve()
        checkpoint = args.smpl_checkpoint or root / 'models/pano2kinematics/nlf/nlf_l_multi_0.3.2.torchscript'
        import yaml

        camera_config = args.camera_config.resolve()
        if not camera_config.is_file():
            parser.error(f'Missing camera profile: {camera_config}')
        profile = yaml.safe_load(camera_config.read_text())
        assets = [profile['pipeline_config'], profile['nlf']['weights'], profile['detection']['yolo_weights']]
        if args.init_mode == 'so3':
            assets.append(profile['so3']['orientation_gate_nlf_weights'])
        shape_inputs = () if generic else (args.fit / 'fit.npz', args.fit / 'metadata.json')
        for path in (*shape_inputs, checkpoint, args.placement,
                     root / 'scripts/panoramics_launcher.py', root / 'scripts/run_panoramics.py',
                     *(root / asset for asset in assets)):
            if not path.is_file():
                parser.error(f'Missing live input: {path}')
    if args.max_frames is not None and args.max_frames < 1:
        parser.error('--max-frames must be positive')
    live = args.run_dir.resolve()
    if live.exists():
        parser.error(f'--run-dir must name a new directory: {live}')
    cache = args.cache.resolve() if args.simulator_only else live / 'cache'
    ipc_id = hashlib.sha256(os.fsencode(live)).hexdigest()[:12]
    split_run = args.simulator_only or args.producer_only
    topic = args.topic or ('/smpl_nlf/pose' if split_run else f'/smpl_nlf/run_{ipc_id}/pose')
    ipc = Path(tempfile.gettempdir()) / f'snlf-{os.getuid()}-{ipc_id}'
    if len(os.fsencode(ipc / 'camera.sock.15')) >= 108:
        parser.error('Temporary directory path is too long for live Unix sockets')
    socket = str(ipc / 'camera.sock')
    gui_socket = ipc / 'mc_rtc'
    env = dict(os.environ, SMPLH_CACHE=str(cache),
               SMPL_LIVE_STATUS_PATH=str(live / 'simulator-status.json'),
               SMPL_LIVE_TIMEOUT_S='5', SMPL_LIVE_HOLD_FOR_CONTROL='1', SMPLH_CONTACT_MODE='off',
               SMPLH_DISTANCE_DISABLE='1',
               MC_MUJOCO_GUI_PUB_URI=f'ipc://{gui_socket}_pub.ipc',
               MC_MUJOCO_GUI_REP_URI=f'ipc://{gui_socket}_rep.ipc')
    for key in ('SMPL_STATIONARY_ROBOT', 'SMPL_LIVE_PATH', 'SMPL_NLF_ROS_TOPIC'):
        env.pop(key, None)
    if args.packet:
        env['SMPL_LIVE_PATH'] = str(args.packet.resolve())
    else:
        env['SMPL_NLF_ROS_TOPIC'] = topic
    commands = []
    if not args.simulator_only:
        # Keep the launcher and producer on the same package across cwd and interpreter changes.
        env['PYTHONPATH'] = os.pathsep.join(filter(None, (
            str(RESOURCES.parent), env.get('PYTHONPATH'),
        )))
        from .panoramics import load_launcher
        python = str(args.producer_python.expanduser().absolute()) if args.producer_python else sys.executable
        if not Path(python).is_file() or not os.access(python, os.X_OK):
            parser.error(f'Producer Python is not executable: {python}')
        if not args.dry_run and python != sys.executable:
            os.execve(python, [python, '-B', '-P', '-m', 'smpl_nlf.run', *sys.argv[1:]], env)
        if not args.dry_run:
            check = subprocess.run([python, '-c', 'import rclpy; from std_msgs.msg import UInt8MultiArray'],
                                   env=env, capture_output=True, text=True)
            if check.returncode:
                parser.error(f'Source ROS 2 before launching and use a compatible producer Python\n{check.stderr}')
        if generic:
            state = Path(os.environ.get('XDG_CACHE_HOME') or Path.home() / '.cache') / 'smpl-nlf'
            if args.dry_run:
                args.fit = state / '<generic-shape>' / 'fit'
            else:
                from .generic_body import prepare_generic_body

                args.fit, args.cache = prepare_generic_body(checkpoint, args.smpl_topology, state)
        module = load_launcher(root) if not args.dry_run else None
        camera_env = module.insta_gst_env() if module else env
        producer_env = dict(env)
        if 'GST_PLUGIN_PATH' in camera_env:
            producer_env['GST_PLUGIN_PATH'] = camera_env['GST_PLUGIN_PATH']
        check_script = root / 'scripts/check_python.py'
        if module and check_script.is_file():
            check = subprocess.run([python, str(check_script), '--live', '--cuda'],
                                   cwd=root, env=producer_env, capture_output=True, text=True)
            if check.returncode:
                parser.error(f'PANORAMICS preflight failed with {python}\n{check.stdout}{check.stderr}')
        commands.append(('camera', [str(camera_path), '--socket', socket], root, camera_env))
        producer = [python, '-B', '-P', '-m', 'smpl_nlf.live', '--live-shape-fit', str(args.fit.resolve()),
                    '--live-cache', str(cache), '--live-placement', str(args.placement.resolve()),
                    '--live-topic', topic, '--live-metrics', str(live / 'latest.producer.jsonl'),
                    '--panoramics-root', str(root),
                    '--smpl-checkpoint', str(checkpoint.resolve()),
                    '--smpl-output', '--config', str(args.camera_config.resolve()),
                    '--init-mode', args.init_mode, '--no-rtosim', '--live', '--shm-socket', socket,
                    '--frame-width', '2560', '--frame-height', '1280', '--device', 'cuda:0',
                    '--live-fit-device', 'cpu',
                    '--output-root', str(live / ('recording-' + time.strftime('%Y%m%d-%H%M%S')))]
        if not args.headless:
            producer.append('--display')
        if args.max_frames is not None:
            producer.extend(['--max-frames', str(args.max_frames)])
        if args.resume_initialization is not None:
            producer.extend(['--live-resume-initialization', str(args.resume_initialization.resolve())])
        commands.append(('producer', producer, live, producer_env))
    if not args.producer_only:
        simulator = [str(simulator_path), '--sync', '-f', str(live / 'mc_rtc.yaml'),
                     '--mujoco-config', str(live / 'mc_mujoco.yaml')]
        if args.headless or args.simulator_headless:
            simulator.extend(['--without-visualization', '--without-mc-rtc-gui'])
        commands.append(('simulator', simulator, live, env))
    if args.dry_run:
        import shlex
        if not args.packet:
            print(f'ROS 2 pose topic: {topic}')
        for name, command, cwd, child_env in commands:
            print(name + ': ' + shlex.join(command))
        return 0
    live.mkdir(parents=True, exist_ok=False)
    ipc.mkdir(mode=0o700)
    processes = []
    logs = []
    def stop(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, stop)
    try:
        if not args.producer_only:
            import yaml

            profile = yaml.safe_load((CONFIG / 'kinova_live.yaml').read_text())
            profile.update(LogDirectory=str(live))
            if args.packet:
                profile.update(Plugins=[], ClearGlobalPluginPath=True)
            profile['ControllerModulePaths'] = [str(live / 'controller')]
            profile['GUIServer']['IPC'] = {'Socket': str(gui_socket)}
            (live / 'mc_rtc.yaml').write_text(yaml.safe_dump(profile))
            shutil.copyfile(CONFIG / 'mujoco_live.yaml', live / 'mc_mujoco.yaml')
            config_dir = live / 'controller/etc'
            config_dir.mkdir(parents=True)
            shutil.copyfile(CONFIG / 'kinova_controller.yaml',
                            config_dir / 'KinovaPositionSSMPFLController.yaml')
        if not args.simulator_only:
            stage_live_cache(args.cache, cache, args.fit, args.placement)
        for name, command, cwd, child_env in commands:
            if name == 'camera':
                if module.unix_socket_listening(Path(socket)):
                    raise RuntimeError(f'Camera socket is already in use: {socket}')
                for attempt in range(3):
                    module.remove_stale_sockets(socket)
                    log = (live / 'camera.log').open('w' if attempt == 0 else 'a')
                    logs.append(log)
                    if attempt:
                        log.write(f'Retrying camera startup ({attempt + 1}/3)\n')
                        log.flush()
                    process = subprocess.Popen(command, cwd=cwd, env=child_env, stdout=log,
                                               stderr=subprocess.STDOUT, start_new_session=True)
                    processes.append(process)
                    deadline = time.monotonic() + 15
                    ready = False
                    while process.poll() is None and time.monotonic() < deadline:
                        if module.unix_socket_listening(Path(socket)):
                            time.sleep(.25)
                            if process.poll() is None:
                                ready = True
                                print(f'camera: PID {process.pid}; log: {live / "camera.log"}', flush=True)
                                break
                        time.sleep(.1)
                    if ready:
                        break
                    if process.poll() is None:
                        os.killpg(process.pid, signal.SIGTERM)
                        try:
                            process.wait(timeout=5)
                        except subprocess.TimeoutExpired:
                            os.killpg(process.pid, signal.SIGKILL)
                            process.wait()
                    log.write(f'Camera exited before the stream was ready (status {process.returncode})\n')
                    log.flush()
                    processes.remove(process)
                else:
                    raise RuntimeError(f'Camera failed to start after 3 attempts; check {live / "camera.log"}')
                continue
            log = (live / (name + '.log')).open('w')
            logs.append(log)
            process = subprocess.Popen(command, cwd=cwd, env=child_env, stdout=log,
                                       stderr=subprocess.STDOUT, start_new_session=True)
            processes.append(process)
            print(f'{name}: PID {process.pid}; log: {live / (name + ".log")}', flush=True)
        if not args.simulator_only:
            if args.init_mode == 'legacy':
                print('Stand in view for person detection, then move naturally.', flush=True)
            elif args.resume_initialization is None:
                print('Hold a T-pose for initialization, then move naturally.', flush=True)
        while all(process.poll() is None for process in processes):
            time.sleep(.25)
        for (name, _, _, _), process in zip(commands, processes):
            if process.poll() is not None:
                print(f'{name} exited with status {process.returncode}; see {live / (name + ".log")}',
                      file=sys.stderr, flush=True)
        if not args.simulator_only and processes[1].poll() is not None:
            frames = Path(producer[producer.index('--output-root') + 1]) / 'frames.jsonl'
            if frames.is_file():
                with frames.open() as stream:
                    rows = [json.loads(line) for line in stream]
                if len(rows) > 1:
                    elapsed = rows[-1]['timestamp_s'] - rows[0]['timestamp_s']
                    if elapsed > 0:
                        tracking_intervals = [rows[i]['timestamp_s'] - rows[i-1]['timestamp_s']
                                              for i in range(1, len(rows))
                                              if rows[i]['controller_state'] == 'tracking'
                                              and rows[i-1]['controller_state'] == 'tracking'
                                              and rows[i]['timestamp_s'] > rows[i-1]['timestamp_s']]
                        tracking_rate = (f'; median tracking interval: '
                                         f'{1 / statistics.median(tracking_intervals):.2f} FPS'
                                         if tracking_intervals else '')
                        print(f'processed: {len(rows)} frames in {elapsed:.2f}s '
                              f'({(len(rows) - 1) / elapsed:.2f} FPS); '
                              f'valid predictions: {sum(bool(row.get("prediction_path")) for row in rows)}'
                              f'{tracking_rate}',
                              flush=True)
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
        shutil.rmtree(ipc)


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (RuntimeError, OSError, ValueError, KeyError) as error:
        print(f'smpl_nlf.run: {error}', file=sys.stderr)
        sys.exit(1)
