#!/usr/bin/env python3
"""Run the CBSF experiment with a standalone SensONE EtherCAT sensor."""

import argparse
import copy
import json
import math
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import tempfile
import time

import yaml


ROOT = Path(__file__).resolve().parent
CONTROLLER = 'KinovaPositionSSMPFLController'
SENSOR = 'bft_sens_ecat_m8'
TOPIC = f'/{SENSOR}/bota_frame'


def load_yaml(path):
    data = yaml.safe_load(path.read_text())
    if not isinstance(data, dict):
        raise ValueError(f'Expected a configuration mapping in {path}')
    return data


def controller_profile(path):
    local = load_yaml(path)
    profile = load_yaml(ROOT / '.config/mc_rtc/controllers' / f'{CONTROLLER}.yaml')
    trial = local['SensorImpact']
    required = ('FixtureFace', 'FixtureAxis', 'FixtureRadius', 'FixtureThickness', 'Clearance',
                'TargetPenetration', 'MaxTravel', 'PositionTolerance', 'OrientationToleranceRad',
                'LateralToleranceM', 'ContactForceN', 'ReleaseForceN', 'MaxForceN')
    for key in required:
        if trial.get(key) is None:
            raise ValueError(f'Measure or configure SensorImpact.{key} in {path}')
    for name in ('FixtureFace', 'FixtureAxis'):
        if len(trial[name]) != 3 or not all(math.isfinite(v) for v in trial[name]):
            raise ValueError(f'SensorImpact.{name} must contain three finite values')
    if not isinstance(trial.get('PauseBeforeApproach', False), bool):
        raise ValueError('SensorImpact.PauseBeforeApproach must be a boolean')
    for name in required[2:]:
        if not math.isfinite(trial[name]) or trial[name] < 0:
            raise ValueError(f'SensorImpact.{name} must be finite and nonnegative')
        if name != 'ReleaseForceN' and trial[name] == 0:
            raise ValueError(f'SensorImpact.{name} must be positive')
    if (not any(trial['FixtureAxis']) or trial['TargetPenetration'] >= trial['MaxTravel']
            or not trial['ReleaseForceN'] < trial['ContactForceN'] < trial['MaxForceN']
            or trial['OrientationToleranceRad'] >= 0.5
            or trial['LateralToleranceM'] >= trial['FixtureRadius']
            or trial.get('ForceSign', 1.0) not in (-1.0, 1.0)):
        raise ValueError('Invalid fixture axis, travel, alignment or contact thresholds')
    for key in ('ForceMaxN', 'JointVelocityPercent', 'StoppingTimeSeconds', 'DistanceMarginM'):
        if local.get(key) is None or not math.isfinite(local[key]):
            raise ValueError(f'Configure {key} in {path}')
    if (local['ForceMaxN'] <= 0 or not 0 < local['JointVelocityPercent'] <= 1
            or local['StoppingTimeSeconds'] <= 0 or local['DistanceMarginM'] < 0):
        raise ValueError('Invalid SSM+PFL or joint velocity parameters')
    profile['SensorImpact'].update(trial)
    profile['SensorImpact'].update(Source='Bota', Region='right_hand', Body=f'{SENSOR}_wrench', Link='joint_7',
                                   Point=[0.0, 0.0, 0.0], ForceSensor='BotaForceSensor')
    profile['JointVelocityPercent'] = local['JointVelocityPercent']
    constraint = profile['constraints'][0]
    constraint['StoppingTimeSeconds'] = local['StoppingTimeSeconds']
    constraint['Regions']['right_hand'].update(ForceMaxN=local['ForceMaxN'],
                                               DistanceMarginM=local['DistanceMarginM'])
    return profile


def global_config(real_home):
    root = real_home / '.config/mc_rtc'
    path = root / 'mc_rtc.conf'
    if not path.is_file():
        path = root / 'mc_rtc.yaml'
    existing = load_yaml(path)
    kortex = copy.deepcopy(existing['Kortex'])
    named = dict(kortex.get('kinova_bota', kortex.get('kinova', {})))
    default = kortex.get('default', {})
    if not named.get('ip', default.get('ip', kortex.get('ip'))):
        raise ValueError('Configure the physical Kinova connection in the local Kortex configuration')
    named['init_posture'] = dict(named.get('init_posture', {}), on_startup=False)
    kortex['kinova_bota'] = named
    return {'MainRobot': 'KinovaBota', 'Enabled': CONTROLLER, 'Timestep': 0.001,
            'Plugins': ['BotaForceSensor'], 'ClearGlobalPluginPath': True,
            'LogPolicy': 'threaded', 'GUIServer': {'Enable': True}, 'Kortex': kortex}


def make_config_home(directory, profile, config, real_home, plugin):
    root = directory / '.config/mc_rtc'
    (root / 'controllers').mkdir(parents=True)
    (root / 'plugins').mkdir()
    plugin_dir = directory / 'plugins'
    plugin_dir.mkdir()
    (plugin_dir / plugin.name).symlink_to(plugin)
    config['GlobalPluginPaths'] = [str(plugin_dir)]
    config_file = root / 'mc_rtc.yaml'
    config_file.touch(mode=0o600)
    config_file.write_text(yaml.safe_dump(config))
    (root / 'controllers' / f'{CONTROLLER}.yaml').write_text(yaml.safe_dump(profile))
    (root / 'plugins/BotaForceSensor.yaml').write_text(yaml.safe_dump(
        {'Sensor': 'BotaForceSensor', 'Frame': f'{SENSOR}_wrench', 'Topic': TOPIC,
         'MaxSampleAgeSeconds': 0.01}))
    local_share = real_home / '.local/share/mc_rtc'
    if local_share.is_dir():
        share = directory / '.local/share'
        share.mkdir(parents=True)
        (share / 'mc_rtc').symlink_to(local_share, target_is_directory=True)


def wait_for_sensor(driver):
    import rclpy
    from bota_driver.msg import BotaFrame
    from rclpy.qos import qos_profile_sensor_data

    rclpy.init()
    node = rclpy.create_node('cbsf_bota_preflight')
    consecutive = 0
    previous = None

    def receive(message):
        nonlocal consecutive, previous
        if message.timestamp == previous:
            return
        previous = message.timestamp
        wrench = message.wrench.wrench
        values = (wrench.force.x, wrench.force.y, wrench.force.z,
                  wrench.torque.x, wrench.torque.y, wrench.torque.z)
        valid = (not (message.invalid or message.overrange or message.raw or message.throttled)
                 and message.wrench.header.frame_id == f'{SENSOR}_wrench'
                 and all(math.isfinite(v) for v in values))
        consecutive = consecutive + 1 if valid else 0

    subscription = node.create_subscription(BotaFrame, TOPIC, receive, qos_profile_sensor_data)
    try:
        deadline = time.monotonic() + 10
        while consecutive < 10 and time.monotonic() < deadline and (driver is None or driver.poll() is None):
            rclpy.spin_once(node, timeout_sec=0.1)
        if consecutive < 10:
            raise RuntimeError('No stream of valid Bota measurements. Check the EtherCAT connection and driver.')
    finally:
        node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown()


def stop(process):
    if process is not None and process.poll() is None:
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--driver-config', type=Path, required=True)
    parser.add_argument('--fixture-config', type=Path)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument('--sensor-only', action='store_true')
    modes.add_argument('--existing-driver', action='store_true', help='Use a running, already tared Bota driver')
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args()
    driver_path = args.driver_config.expanduser().resolve()
    try:
        driver_settings = json.loads(driver_path.read_text())['driver_config']
        if (driver_settings['product_name'] != 'BFT-SENS-ECAT-M8'
                or not driver_settings['serial_number']
                or driver_settings['communication_interface_name'] != 'CANopen_over_EtherCAT_gen0'
                or not driver_settings['communication_interface_params']['network_interface']):
            raise ValueError('Configure the confirmed Bota model, its serial number and its dedicated EtherCAT network interface')
        if not args.sensor_only:
            if args.fixture_config is None:
                raise ValueError('--fixture-config is required for the hardware controller')
            profile = controller_profile(args.fixture_config.expanduser().resolve())
            real_home = Path.home()
            config = global_config(real_home)
            binary = shutil.which('mc_kortex')
            if not binary:
                raise ValueError('Source the installed mc_rtc environment first')
            plugin = Path(binary).resolve().parent.parent / 'lib/mc_plugins/BotaForceSensor.so'
            if not plugin.is_file():
                raise ValueError('Build the BotaForceSensor plugin with WITH_Kinova_Bota=ON')
    except (OSError, ValueError, KeyError, TypeError) as error:
        parser.error(str(error))

    driver_command = ['ros2', 'run', 'bota_driver', 'bota_driver_node', '--ros-args',
                      '-r', f'__node:={SENSOR}', '-p', f'config_file:={driver_path}', '-p', 'output_rate:=1000.0']
    if args.dry_run:
        print('Use existing Bota driver' if args.existing_driver else shlex.join(driver_command))
        if not args.sensor_only:
            print('mc_kortex (KinovaBota, isolated CBSF configuration, after valid Bota samples)')
        return 0
    if args.sensor_only:
        return subprocess.call(driver_command)

    with tempfile.TemporaryDirectory(prefix='cbsf-hardware-') as directory:
        make_config_home(Path(directory), profile, config, real_home, plugin)
        env = dict(os.environ, HOME=directory, XDG_CONFIG_HOME=str(Path(directory) / '.config'))
        env.pop('MC_RTC_CONTROLLER_CONFIG', None)
        env.pop('CBSF_AUTO_START', None)
        driver = None if args.existing_driver else subprocess.Popen(driver_command)
        controller = None
        try:
            wait_for_sensor(driver)
            controller = subprocess.Popen([binary], env=env)
            while controller.poll() is None and (driver is None or driver.poll() is None):
                time.sleep(0.1)
            return controller.returncode if controller.returncode is not None else 1
        except KeyboardInterrupt:
            return 130
        finally:
            stop(controller)
            stop(driver)


if __name__ == '__main__':
    raise SystemExit(main())
