"""Run live articulated human tracking with Kinova SSM/PFL simulation or hardware."""
import argparse
import copy
import json
import os
from pathlib import Path
import hashlib
import shutil
import signal
import tempfile
import statistics
import subprocess
import sys
import time
from uuid import uuid4

RESOURCES = Path(__file__).resolve().parent
CONFIG = RESOURCES / 'config'
CAMERA_CONFIG = RESOURCES / 'camera/panoramics_nlf_s_2560.yaml'


LOCAL_PATH_OPTIONS = ('panoramics_root', 'placement', 'smpl_checkpoint', 'camera_config',
                      'run_root', 'producer_python')
LEGACY_BODY_OPTIONS = {'fit', 'cache', 'smpl_topology'}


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
            if key in LEGACY_BODY_OPTIONS:
                continue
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


def live_environment(topic, gui_socket):
    env = dict(os.environ, NLF_HUMAN_POSE_TOPIC=topic, SMPLH_CONTACT_MODE='off',
               MC_MUJOCO_GUI_PUB_URI=f'ipc://{gui_socket}_pub.ipc',
               MC_MUJOCO_GUI_REP_URI=f'ipc://{gui_socket}_rep.ipc')
    for key in ('SMPLH_CACHE', 'SMPL_NLF_ROS_TOPIC', 'SMPL_NLF_HARDWARE'):
        env.pop(key, None)
    return env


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


def hardware_configuration():
    """Read Kortex settings without inheriting unrelated global controller settings."""
    import yaml

    root = Path.home() / '.config/mc_rtc'
    path = root / 'mc_rtc.conf'
    if not path.is_file():
        path = root / 'mc_rtc.yaml'
    config = yaml.safe_load(path.read_text()) or {}
    kortex = copy.deepcopy(config.get('Kortex', {}))
    if not isinstance(kortex, dict):
        raise ValueError('Kortex must be a mapping')
    kinova = kortex.get('kinova', {})
    defaults = kortex.get('default', {})
    if not isinstance(kinova, dict) or not isinstance(defaults, dict):
        raise ValueError('Kortex.kinova and Kortex.default must be mappings')
    if not kinova.get('ip', defaults.get('ip', kortex.get('ip'))):
        raise ValueError('Configure the physical Kinova IP under Kortex.kinova or Kortex.default')
    kortex['kinova'] = dict(kinova, low_level_type='base',
                            init_posture=dict(kinova.get('init_posture', {}), on_startup=False))
    return kortex


def load_live_profile(controller_directory=None, initialize=False):
    """Load the shipped defaults and the local NLF region configuration."""
    import yaml

    profile = yaml.safe_load((CONFIG / 'kinova_live.yaml').read_text())
    directory = controller_directory or Path.home() / '.config/mc_rtc/controllers'
    for suffix in ('.conf', '.yaml', '.yml'):
        path = directory / ('KinovaPositionSSMPFLController' + suffix)
        if path.is_file():
            local = yaml.safe_load(path.read_text()) or {}
            if 'constraints' in local:
                profile['constraints'] = local['constraints']
            elif initialize:
                raise ValueError(f'Add the ssmPfl constraint table from kinova_live.yaml to {path}')
            if 'HumanConvexes' in local.get('SSMPFL', {}):
                profile['SSMPFL']['HumanConvexes'] = local['SSMPFL']['HumanConvexes']
            break
    else:
        if initialize:
            directory.mkdir(parents=True, exist_ok=True)
            path = directory / 'KinovaPositionSSMPFLController.yaml'
            with path.open('x') as stream:
                yaml.safe_dump({'constraints': profile['constraints']}, stream)
    safety = profile['SSMPFL']
    constraints = [entry for entry in profile['constraints'] if entry.get('type') == 'ssmPfl']
    if len(constraints) != 1 or set(constraints[0].get('Regions', {})) != set(safety['HumanConvexes']):
        raise ValueError('Every configured human region requires a parameter row and hull mapping')
    if any(not names for names in safety['HumanConvexes'].values()):
        raise ValueError('Every configured human region requires at least one hull')
    return profile


def hardware_profiles(profile, prefix, live, kortex):
    """Use one controller for filtering and control; the viewer only mirrors it."""
    viewer = copy.deepcopy(profile)
    viewer.update(Plugins=[], ClearGlobalPluginPath=True, GlobalPluginPaths=[],
                  IncludeHalfSitController=False, Log=False, GUIServer={'Enable': False})
    plugin_dir = live / 'plugins'
    plugin_dir.mkdir()
    (plugin_dir / 'SMPLNLF.so').symlink_to(prefix / 'lib/mc_plugins/SMPLNLF.so')
    profile.update(Timestep=0.001, IncludeHalfSitController=False, ClearGlobalPluginPath=True,
                   GlobalPluginPaths=[str(plugin_dir)], Kortex=kortex)
    profile['SSMPFL']['PauseOnTrackingLoss'] = False
    return viewer


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--hardware', action='store_true', help='Use mc_kortex for the physical Kinova')
    parser.add_argument('--simulator-only', action='store_true', help='Use an already running producer')
    parser.add_argument('--dry-run', action='store_true', help='Print commands without starting processes')
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--no-mujoco', action='store_true', help='Skip the hardware MuJoCo viewer')
    parser.add_argument('--simulator-headless', action='store_true',
                        help='Disable simulator visualization')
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
    parser.add_argument('--topic', help='ROS 2 pose topic (required with --simulator-only)')
    parser.add_argument('--panoramics-root', type=Path)
    parser.add_argument('--smpl-checkpoint', type=Path, help='NLF checkpoint defining the landmark queries')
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
    prefix = Path(hardware_path if args.hardware else simulator_path).absolute().parent.parent
    if args.hardware:
        if not (prefix / 'lib/mc_plugins/SMPLNLF.so').is_file():
            parser.error('SMPLNLF plugin is required for hardware tracking')
        try:
            kortex = hardware_configuration()
        except (OSError, ValueError, TypeError) as error:
            parser.error(f'Cannot read Kortex configuration: {error}')
    description = (prefix / 'share/human_description').resolve()
    human_urdf = description / 'urdf/human.urdf'
    if not human_urdf.is_file():
        parser.error(f'human_description URDF not found: {human_urdf}')
    if args.simulator_only:
        if not args.topic:
            parser.error('--simulator-only requires --topic')
    else:
        if not camera_path or not Path(camera_path).is_file():
            parser.error('insta360_streamer is required in --prefix/bin or PATH')
        if not args.panoramics_root:
            parser.error('Set panoramics_root in the live config or pass --panoramics-root')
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
        for path in (checkpoint, args.placement,
                     root / 'scripts/panoramics_launcher.py', root / 'scripts/run_panoramics.py',
                     *(root / asset for asset in assets)):
            if not path.is_file():
                parser.error(f'Missing live input: {path}')
    if args.max_frames is not None and args.max_frames < 1:
        parser.error('--max-frames must be positive')
    live = args.run_dir.resolve()
    if live.exists():
        parser.error(f'--run-dir must name a new directory: {live}')
    ipc_id = hashlib.sha256(os.fsencode(live)).hexdigest()[:12]
    ipc = Path(tempfile.gettempdir()) / f'snlf-{os.getuid()}-{ipc_id}'
    if len(os.fsencode(ipc / 'camera.sock.15')) >= 108:
        parser.error('Temporary directory path is too long for live Unix sockets')
    socket = str(ipc / 'camera.sock')
    gui_socket = (Path(tempfile.gettempdir()) / 'mc_rtc'
                  if args.hardware and not mujoco_needed else ipc / 'mc_rtc')
    topic = args.topic or f'/nlf/run_{ipc_id}/human_pose'
    env = live_environment(topic, gui_socket)
    python_paths = (str(RESOURCES.parent), env.get('PYTHONPATH'))
    env['PYTHONPATH'] = os.pathsep.join(filter(None, python_paths))
    inherited_prefixes = env.get('AMENT_PREFIX_PATH')
    env['AMENT_PREFIX_PATH'] = os.pathsep.join(filter(None, (str(prefix), inherited_prefixes)))
    commands = []
    if not args.simulator_only:
        from .panoramics import load_launcher
        python = str(args.producer_python.expanduser().absolute()) if args.producer_python else sys.executable
        if not Path(python).is_file() or not os.access(python, os.X_OK):
            parser.error(f'Producer Python is not executable: {python}')
        if not args.dry_run and python != sys.executable:
            os.execve(python, [python, '-B', '-m', 'smpl_nlf.run', *sys.argv[1:]], env)
        if not args.dry_run:
            check = subprocess.run([python, '-c', 'import rclpy; from std_msgs.msg import UInt8MultiArray'],
                                   env=env, capture_output=True, text=True)
            if check.returncode:
                parser.error(f'Source ROS 2 and use a compatible producer Python\n{check.stderr}')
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
        producer = [python, '-m', 'smpl_nlf.live', '--live-human-urdf', str(human_urdf), '--live-placement', str(args.placement.resolve()),
                    '--live-topic', topic, '--live-metrics', str(live / 'latest.producer.jsonl'),
                    '--panoramics-root', str(root),
                    '--smpl-checkpoint', str(checkpoint.resolve()),
                    '--config', str(args.camera_config.resolve()),
                    '--init-mode', args.init_mode, '--no-rtosim', '--live', '--shm-socket', socket,
                    '--frame-width', str(width), '--frame-height', str(height), '--device', 'cuda:0',
                    '--output-root', str(live / ('recording-' + time.strftime('%Y%m%d-%H%M%S')))]
        if not args.headless:
            producer.append('--display')
        if args.max_frames is not None:
            producer.extend(['--max-frames', str(args.max_frames)])
        if args.resume_initialization is not None:
            producer.extend(['--live-resume-initialization', str(args.resume_initialization.resolve())])
        commands.append(('producer', producer, live, producer_env))
    if args.hardware:
        hardware_env = dict(env, MC_RTC_CONTROLLER_CONFIG=str(live / 'mc_rtc.yaml'))
        if mujoco_needed:
            viewer_env = dict(env, MC_RTC_CONTROLLER_CONFIG=str(live / 'viewer.yaml'))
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
        print(f'Hardware controller CPUs: {control_cpus}; application CPUs: {application_cpus}', flush=True)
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
    live.mkdir(mode=0o700 if args.hardware else 0o777, parents=True, exist_ok=False)
    ipc.mkdir(mode=0o700)
    processes = []
    logs = []
    def stop(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, stop)
    try:
        import yaml

        profile = load_live_profile(initialize=True)
        profile.update(LogDirectory=str(live))
        profile['GUIServer']['IPC'] = {'Socket': str(gui_socket)}
        from .human_scene import create_human_scene
        from .placement import load_placement
        from .scene import set_camera_marker

        scene = live / 'human.xml'
        safety = profile['SSMPFL']
        safety['HumanAdditionalConvexes'] = create_human_scene(description, safety['HumanConvexes'], scene)
        if args.hardware:
            viewer_profile = hardware_profiles(profile, prefix, live, kortex)
            if mujoco_needed:
                (live / 'viewer.yaml').write_text(yaml.safe_dump(viewer_profile))
        config_path = live / 'mc_rtc.yaml'
        config_path.write_text(yaml.safe_dump(profile))
        if args.hardware:
            config_path.chmod(0o600)
        set_camera_marker(scene, load_placement(args.placement))
        (live / 'mc_mujoco.yaml').write_text(yaml.safe_dump(dict(objects={
            'human_display': dict(xmlModelPath=str(scene), trackedRobot='human')
        })))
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
