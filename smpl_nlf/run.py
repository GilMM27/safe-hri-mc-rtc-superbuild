"""Run the persistent live camera, dense fitter, and Kinova SSM/PFL simulator."""
import argparse
import json
import math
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
    from .placement import load_placement
    from .scene import set_camera_marker

    shutil.copytree(source, cache)
    mesh = ET.parse(cache / 'human.xml')
    for element in mesh.findall('./asset/mesh'):
        if Path(element.get('file', '')).name == 'surface.obj':
            element.set('file', 'surface.obj')
    mesh.write(cache / 'human.xml')
    set_camera_marker(cache / 'human.xml', load_placement(placement))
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


def live_environment(cache, topic, live, gui_socket):
    """Configure freshness and control policy explicitly, independent of the shell."""
    return dict(os.environ, SMPLH_CACHE=str(cache), SMPL_NLF_ROS_TOPIC=topic,
                SMPL_LIVE_STATUS_PATH=str(live / 'simulator-status.json'),
                SMPL_LIVE_TIMEOUT_S='5', SMPL_LIVE_HOLD_FOR_CONTROL='1',
                SMPLH_CONTACT_MODE='off',
                MC_MUJOCO_GUI_PUB_URI=f'ipc://{gui_socket}_pub.ipc',
                MC_MUJOCO_GUI_REP_URI=f'ipc://{gui_socket}_rep.ipc')


def hardware_sample_age(prefix):
    """Read the installed and per-user controller settings in mc_rtc load order."""
    import yaml

    name = 'KinovaPositionSSMPFLController'
    timeout = 0.1  # Controller default if no configuration specifies a value.
    for directory in (prefix / 'lib/mc_controller/etc', Path.home() / '.config/mc_rtc/controllers'):
        for suffix in ('.conf', '.yaml', '.yml'):
            path = directory / (name + suffix)
            if path.is_file():
                config = yaml.safe_load(path.read_text()) or {}
                timeout = config.get('SSMPFL', {}).get('MaxSampleAgeSeconds', timeout)
                break
    timeout = float(timeout)
    if not math.isfinite(timeout) or not 0.05 <= timeout <= 10:
        raise ValueError('SSMPFL.MaxSampleAgeSeconds must be in [0.05, 10] for live tracking')
    return timeout


def hardware_cpu_masks():
    """Reserve up to two fast physical cores for cyclic hardware communication."""
    if not hasattr(os, 'sched_getaffinity') or not shutil.which('taskset'):
        return None
    allowed = os.sched_getaffinity(0)
    groups = {}
    try:
        for cpu in sorted(allowed):
            path = Path(f'/sys/devices/system/cpu/cpu{cpu}')
            key = ((path / 'topology/physical_package_id').read_text().strip(),
                   (path / 'topology/core_id').read_text().strip())
            frequency = path / 'cpufreq/cpuinfo_max_freq'
            speed = int(frequency.read_text()) if frequency.exists() else 0
            group = groups.setdefault(key, {'cpus': [], 'speed': speed})
            group['cpus'].append(cpu)
    except (OSError, ValueError):
        return None
    if len(groups) < 2:
        return None
    core_count = 2 if len(groups) >= 4 else 1
    ranked = sorted(groups.values(), key=lambda group: (group['speed'], min(group['cpus'])), reverse=True)
    control = {cpu for group in ranked[:core_count] for cpu in group['cpus']}
    encode = lambda cpus: ','.join(map(str, sorted(cpus)))
    return encode(control), encode(allowed - control)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--hardware', action='store_true', help='Use mc_kortex for the physical Kinova')
    parser.add_argument('--simulator-only', action='store_true', help='Use an already running producer')
    parser.add_argument('--dry-run', action='store_true', help='Print commands without starting processes')
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--no-mujoco', action='store_true', help='Skip launching MuJoCo in hardware mode')
    parser.add_argument('--simulator-headless', action='store_true',
                        help='Disable simulator visualization (legacy alias for --no-mujoco in hardware mode)')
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
    parser.add_argument('--live-max-fit-residual-m', type=float, help='Maximum accepted weighted vertex RMS in meters')
    parser.add_argument('--topic', help='ROS 2 pose topic (required with --simulator-only)')
    parser.add_argument('--panoramics-root', type=Path)
    parser.add_argument('--smpl-checkpoint', type=Path)
    parser.add_argument('--smpl-topology', type=Path, help='Trusted local SMPL model pickle providing mesh faces')
    parser.add_argument('--camera-config', type=Path)
    parser.add_argument('--camera-streamer', type=Path, help='Streamer built for the camera profile resolution')
    parser.add_argument('--producer-python', type=Path, help='Python interpreter with PANORAMICS dependencies')
    args = parser.parse_args()
    if args.no_mujoco and not args.hardware:
        parser.error('--no-mujoco requires --hardware')
    mujoco_needed = not args.hardware or not (args.headless or args.simulator_headless or args.no_mujoco)
    if args.init_mode == 'legacy' and args.resume_initialization is not None:
        parser.error('--resume-initialization requires --init-mode so3')
    apply_local_config(parser, args)
    binary = args.prefix.resolve() / 'bin' if args.prefix else None
    simulator_path = binary / 'mc_mujoco' if binary else shutil.which('mc_mujoco')
    camera_path = binary / 'insta360_streamer' if binary else shutil.which('insta360_streamer')
    if args.camera_streamer is not None:
        camera_path = args.camera_streamer.resolve()
    if mujoco_needed and (not simulator_path or not Path(simulator_path).is_file()):
        parser.error('mc_mujoco is required in --prefix/bin or PATH')
    hardware_path = binary / 'mc_kortex' if binary else shutil.which('mc_kortex')
    if args.hardware and (not hardware_path or not Path(hardware_path).is_file()):
        parser.error('mc_kortex is required for --hardware')
    if args.simulator_only and args.cache is None:
        parser.error('--simulator-only requires --cache')
    if args.cache:
        for name in ('human.xml', 'smplh_cache.bin'):
            if not (args.cache / name).is_file():
                parser.error(f'Missing live cache file: {args.cache / name}')
    if args.simulator_only:
        if not args.topic:
            parser.error('--simulator-only requires --topic')
        if not (args.cache / 'live_identity.txt').is_file():
            parser.error('--simulator-only requires the producer cache with live_identity.txt')
    else:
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
        erp = profile.get('erp') or {}
        width, height = erp.get('width'), erp.get('height')
        if any(type(size) is not int or size <= 0 for size in (width, height)):
            parser.error('Camera profile must define positive integer erp.width and erp.height')
        if (width, height) != (2560, 1280) and args.camera_streamer is None:
            parser.error('Pass --camera-streamer built for the requested camera profile resolution')
        assets = [profile['pipeline_config'], profile['nlf']['weights'], profile['detection']['yolo_weights']]
        if args.init_mode == 'so3':
            assets.append(profile['so3']['orientation_gate_nlf_weights'])
        shape_inputs = () if generic else (args.fit / 'fit.npz', args.fit / 'metadata.json')
        for path in (*shape_inputs, checkpoint, args.placement,
                     root / 'scripts/panoramics_launcher.py', root / 'scripts/run_panoramics.py',
                     *(root / asset for asset in assets)):
            if not path.is_file():
                parser.error(f'Missing live input: {path}')
    if args.live_max_fit_residual_m is not None:
        if args.simulator_only or not math.isfinite(args.live_max_fit_residual_m) or args.live_max_fit_residual_m <= 0:
            parser.error('--live-max-fit-residual-m requires an internal producer and a finite positive value')
    if args.max_frames is not None and args.max_frames < 1:
        parser.error('--max-frames must be positive')
    live = args.run_dir.resolve()
    if live.exists():
        parser.error(f'--run-dir must name a new directory: {live}')
    cache = args.cache.resolve() if args.simulator_only else live / 'cache'
    ipc_id = hashlib.sha256(os.fsencode(live)).hexdigest()[:12]
    ipc = Path(tempfile.gettempdir()) / f'snlf-{os.getuid()}-{ipc_id}'
    if len(os.fsencode(ipc / 'camera.sock.15')) >= 108:
        parser.error('Temporary directory path is too long for live Unix sockets')
    socket = str(ipc / 'camera.sock')
    gui_socket = (Path(tempfile.gettempdir()) / 'mc_rtc'
                  if args.hardware and not mujoco_needed else ipc / 'mc_rtc')
    topic = args.topic or f'/smpl_nlf/run_{ipc_id}/pose'
    env = live_environment(cache, topic, live, gui_socket)
    env.pop('SMPL_NLF_HARDWARE', None)
    if args.hardware:
        try:
            sample_age = hardware_sample_age(Path(hardware_path).resolve().parent.parent)
        except (OSError, ValueError, TypeError) as error:
            parser.error(f'Cannot read hardware tracking timeout: {error}')
        env['SMPL_LIVE_TIMEOUT_S'] = str(sample_age)
    env.pop('SMPL_STATIONARY_ROBOT', None)
    commands = []
    if not args.simulator_only:
        from .panoramics import load_launcher
        python = str(args.producer_python.expanduser().absolute()) if args.producer_python else sys.executable
        if not Path(python).is_file() or not os.access(python, os.X_OK):
            parser.error(f'Producer Python is not executable: {python}')
        if not args.dry_run and python != sys.executable:
            os.execv(python, [python, '-B', '-m', 'smpl_nlf.run', *sys.argv[1:]])
        if not args.dry_run:
            check = subprocess.run([python, '-c', 'import rclpy; from std_msgs.msg import UInt8MultiArray'],
                                   env=env, capture_output=True, text=True)
            if check.returncode:
                parser.error(f'Source ROS 2 and use a compatible producer Python\n{check.stderr}')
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
        producer = [python, '-m', 'smpl_nlf.live', '--live-shape-fit', str(args.fit.resolve()),
                    '--live-cache', str(cache), '--live-placement', str(args.placement.resolve()),
                    '--live-topic', topic, '--live-metrics', str(live / 'latest.producer.jsonl'),
                    '--panoramics-root', str(root),
                    '--smpl-checkpoint', str(checkpoint.resolve()),
                    '--smpl-output', '--config', str(args.camera_config.resolve()),
                    '--init-mode', args.init_mode, '--no-rtosim', '--live', '--shm-socket', socket,
                    '--frame-width', str(width), '--frame-height', str(height), '--device', 'cuda:0',
                    '--live-fit-device', 'cpu',
                    '--output-root', str(live / ('recording-' + time.strftime('%Y%m%d-%H%M%S')))]
        if args.live_max_fit_residual_m is not None:
            producer.extend(['--live-max-fit-residual-m', str(args.live_max_fit_residual_m)])
        if not args.headless:
            producer.append('--display')
        if args.max_frames is not None:
            producer.extend(['--max-frames', str(args.max_frames)])
        if args.resume_initialization is not None:
            producer.extend(['--live-resume-initialization', str(args.resume_initialization.resolve())])
        commands.append(('producer', producer, live, producer_env))
    if args.hardware:
        hardware_env = dict(env, SMPL_NLF_HARDWARE='1', MC_RTC_CONTROLLER_CONFIG=str(live / 'mc_rtc.yaml'))
        if mujoco_needed:
            viewer_env = dict(env, MC_RTC_CONTROLLER_CONFIG=str(live / 'viewer.yaml'), SMPL_LIVE_HOLD_FOR_CONTROL='0')
            viewer = [str(simulator_path), '--without-controller', '--mujoco-config', str(live / 'mc_mujoco.yaml')]
            commands.append(('viewer', viewer, live, viewer_env))
        commands.append(('controller', [str(hardware_path)], live, hardware_env))
    else:
        simulator = [str(simulator_path), '--sync', '-f', str(live / 'mc_rtc.yaml'),
                     '--mujoco-config', str(live / 'mc_mujoco.yaml')]
        if args.headless or args.simulator_headless:
            simulator.extend(['--without-visualization', '--without-mc-rtc-gui'])
        commands.append(('simulator', simulator, live, env))
    if args.hardware and (masks := hardware_cpu_masks()):
        control_cpus, application_cpus = masks
        print(f'Hardware controller CPUs: {control_cpus}; camera, producer and viewer CPUs: {application_cpus}', flush=True)
        commands = [(name, ['taskset', '-c', control_cpus if name == 'controller' else application_cpus, *command],
                     cwd, child_env) for name, command, cwd, child_env in commands]
    print(f'ROS 2 pose topic: {topic}', flush=True)
    if args.hardware:
        print(f'mc_rtc GUI IPC host: {gui_socket}', flush=True)
    if args.dry_run:
        import shlex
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
        import yaml

        profile = yaml.safe_load((CONFIG / 'kinova_live.yaml').read_text())
        profile.update(LogDirectory=str(live))
        profile['GUIServer']['IPC'] = {'Socket': str(gui_socket)}
        if args.hardware:
            user_config = yaml.safe_load((Path.home() / '.config/mc_rtc/mc_rtc.yaml').read_text())
            if 'kinova' not in user_config.get('Kortex', {}):
                raise RuntimeError('Configure the physical kinova under Kortex.kinova in mc_rtc.yaml first')
            installed_plugins = (binary.parent if binary else Path(hardware_path).resolve().parent.parent) / 'lib/mc_plugins'
            plugin_dir = live / 'plugins'
            plugin_dir.mkdir()
            (plugin_dir / 'SMPLNLF.so').symlink_to(installed_plugins / 'SMPLNLF.so')
            profile.update(Timestep=0.001, IncludeHalfSitController=False,
                           ClearGlobalPluginPath=True, GlobalPluginPaths=[str(plugin_dir)],
                           Kortex={'kinova': dict(user_config['Kortex']['kinova'], low_level_type='base',
                                                  init_posture={'on_startup': False})},
                           robots={'human': {'module': 'SMPLH', 'passive': True}},
                           SSMPFL={'HumanRobot': 'human'})
            if 'cyclic_cpu' in user_config['Kortex']:
                profile['Kortex']['cyclic_cpu'] = user_config['Kortex']['cyclic_cpu']
            viewer_profile = dict(LoadUserConfiguration=False, MainRobot='Kinova', Enabled='Posture',
                                  Timestep=0.001, IncludeHalfSitController=False, Log=False,
                                  Plugins=['SMPLNLF'], ClearGlobalPluginPath=True,
                                  GlobalPluginPaths=[str(plugin_dir)], GUIServer={'Enable': False})
            (live / 'viewer.yaml').write_text(yaml.safe_dump(viewer_profile))
        (live / 'mc_rtc.yaml').write_text(yaml.safe_dump(profile))
        shutil.copyfile(CONFIG / 'mujoco_live.yaml', live / 'mc_mujoco.yaml')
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
            if name == 'controller' and args.hardware and not args.simulator_only:
                if args.init_mode == 'legacy':
                    print('Stand in view for person detection, then move naturally.', flush=True)
                elif args.resume_initialization is None:
                    print('Hold a T-pose for initialization, then move naturally.', flush=True)
            log = (live / (name + '.log')).open('w')
            logs.append(log)
            process = subprocess.Popen(command, cwd=cwd, env=child_env, stdout=log,
                                       stderr=subprocess.STDOUT, start_new_session=True)
            processes.append(process)
            print(f'{name}: PID {process.pid}; log: {live / (name + ".log")}', flush=True)
        if not args.simulator_only and not args.hardware:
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
