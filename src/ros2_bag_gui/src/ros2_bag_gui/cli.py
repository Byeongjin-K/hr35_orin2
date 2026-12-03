"""Terminal recorder: what the Recording tab does, without a window (over SSH, in tmux).

    bagcli status                       settings, free disk, recordings running now
    bagcli profiles [--show NAME]       saved profiles (the GUI's)
    bagcli check   --profile NAME ...   everything Start checks, nothing recorded
    bagcli record  --profile NAME ...   record until Ctrl+C, `bagcli stop` or --duration
    bagcli stop                         stop the recording another bagcli runs

Settings come from the GUI's config.json, then the profile, then --config FILE
(a JSON of the same keys, plus "profile", "topics", "add_topics",
"exclude_topics", "sensors", "duration_s", "decisions"), then the flags.

Each question the GUI asks at Start is a decision here (DECISIONS). Unless told
otherwise it is answered "yes" (DEFAULT_ANSWER): the operator starts the recording
when the machine moves and cannot stop to type. The question is still printed.
"no" stops at it, "ask" asks on the terminal (--decide KEY=..., --ask for all);
with no terminal to ask on, "ask" is "no".
"""
import argparse
import glob
import json
import logging
import os
import shutil
import signal
import sys
import time
from dataclasses import dataclass, fields, replace
from datetime import datetime
from typing import Any, Dict, List, Optional, Tuple

from ros2_bag_gui.config.profiles import ProfileManager, RecordingProfile
from ros2_bag_gui.config.settings import AppSettings, SettingsManager
from ros2_bag_gui.logging_config import cleanup_old_logs, get_logger, setup_logging
from ros2_bag_gui.ros2.sensor_topics import BAG_IMAGE_MODES, CAMERAS, SENSORS, sensor_of, switch_topics
from ros2_bag_gui.ros2.topic_notes import describe_start, slower_than_measured, start_report

logger = get_logger(__name__)

# RecordingStatusPanel's limits; importing it would pull in QtWidgets
DISK_LOW_GB = 20
DISK_CRITICAL_GB = 5
DISK_STOP_GB = 1

STATE_FILE = os.path.join(SettingsManager.CONFIG_DIR, "cli_recording.json")

DECISIONS = {
    'gui_running': "GUI(baggui)가 실행 중이어도 시작",
    'other_recorder': "다른 ros2 bag record가 돌고 있어도 시작",
    'low_disk': f"남은 용량이 {DISK_CRITICAL_GB} GB 미만이어도 시작",
    'missing_topics': "아직 안 올라온 토픽이 있어도 시작 (올라오는 순간부터 녹화)",
    'unloadable_types': "메시지 타입이 설치되지 않은 토픽을 빼고 시작",
    'size_check': "용량이 크거나 같은 데이터를 두 번 저장해도 시작",
    'busy_zed': "이미 SVO2를 녹화 중인 ZED 드라이버를 멈추고 시작",
}
ANSWERS = ('ask', 'yes', 'no')
DEFAULT_ANSWER = 'yes'
MODES = {'lidar': ('bag', 'laz', 'both'), 'camera': ('bag', 'svo2', 'both'),
         'split': ('size', 'time', 'none')}
EXIT_OK, EXIT_FAILED, EXIT_ABORTED = 0, 1, 2


class UsageError(Exception):
    """A setting, profile or config file that cannot be used as given."""


def say(*lines: str) -> None:
    """Print to the terminal and the session log; a terminal gone with SSH is no error."""
    for line in lines:
        logger.info("[cli] %s", line)
        try:
            print(line, flush=True)
        except OSError:
            pass


def fmt_size(n: float) -> str:
    for unit in ('B', 'KB', 'MB', 'GB', 'TB'):
        if n < 1024:
            return f"{n:.1f} {unit}"
        n /= 1024
    return f"{n:.1f} PB"


def fmt_elapsed(seconds: float) -> str:
    s = int(seconds)
    return f"{s // 3600:02d}:{s % 3600 // 60:02d}:{s % 60:02d}"


@dataclass
class Job:
    """What to record and how, resolved from config.json, profile, config file and flags."""
    settings: AppSettings
    profile: Optional[str]
    topics: Optional[List[str]]  # None: what the switched-on sensors tick, as in a GUI without a profile
    baseline_switches: Dict[str, bool]
    baseline_camera_mode: str
    add: List[str]
    exclude: List[str]
    duration_s: float
    decisions: Dict[str, str]
    measure: bool

    @property
    def switches(self) -> Dict[str, bool]:
        return sensor_switches(self.settings)

    @property
    def lidar_modes(self) -> Dict[str, str]:
        return {'boom': self.settings.lidar_boom_mode, 'cabin': self.settings.lidar_cabin_mode}

    @property
    def cameras(self) -> Dict[str, bool]:
        return {s.removeprefix('camera_'): on for s, on in self.switches.items() if s in CAMERAS}


def sensor_switches(settings: AppSettings) -> Dict[str, bool]:
    return {sensor: getattr(settings, f"{sensor}_enabled") for sensor in SENSORS}


def _checked(value, allowed, what: str) -> str:
    if value not in allowed:
        raise UsageError(f"{what}: '{value}' (가능한 값: {', '.join(allowed)})")
    return value


def apply_profile(settings: AppSettings, profile: RecordingProfile) -> AppSettings:
    """A profile's settings over the current ones, all but its output path (as Load Profile does)."""
    changes = dict(
        session_name=profile.session_name_template or settings.session_name,
        split_size_gb=profile.max_bag_size_gb,
        lidar_boom_mode=profile.lidar_boom_mode,
        lidar_cabin_mode=profile.lidar_cabin_mode,
        camera_mode=profile.camera_mode,
    )
    if profile.split_mode is not None:
        changes['split_mode'] = profile.split_mode
    if profile.split_time_minutes is not None:
        changes['split_time_minutes'] = profile.split_time_minutes
    if profile.svo2_camera_serial is not None:
        changes['svo2_camera_serial'] = profile.svo2_camera_serial
    for sensor, on in (profile.sensors or {}).items():
        if sensor in SENSORS:
            changes[f"{sensor}_enabled"] = bool(on)
    return replace(settings, **changes)


SETTING_KEYS = {f.name for f in fields(AppSettings)} - {'last_selected_topics'}
JOB_KEYS = {'profile', 'topics', 'add_topics', 'exclude_topics', 'sensors', 'duration_s',
            'decisions', 'measure'}


def apply_settings(settings: AppSettings, values: Dict[str, Any]) -> AppSettings:
    """AppSettings keys of a config file or of the flags, checked."""
    changes = {}
    for key, value in values.items():
        if key == 'sensors':
            continue
        if key not in SETTING_KEYS:
            raise UsageError(f"알 수 없는 설정 '{key}'")
        if key in ('lidar_boom_mode', 'lidar_cabin_mode'):
            _checked(value, MODES['lidar'], key)
        elif key == 'camera_mode':
            _checked(value, MODES['camera'], key)
        elif key == 'split_mode':
            _checked(value, MODES['split'], key)
        changes[key] = value
    for sensor, on in dict(values.get('sensors') or {}).items():
        changes[f"{sensor}_enabled"] = on
    return replace(settings, **changes)


def parse_sensors(items: List[str]) -> Dict[str, bool]:
    """lidar_cabin=off camera_boom=on -> {'lidar_cabin': False, 'camera_boom': True}."""
    result = {}
    for item in items:
        sensor, _, value = item.partition('=')
        _checked(sensor, tuple(SENSORS), "센서")
        result[sensor] = _checked(value.lower(), ('on', 'off'), f"센서 {sensor}") == 'on'
    return result


def parse_decisions(items: List[str]) -> Dict[str, str]:
    result = {}
    for item in items:
        key, _, value = item.partition('=')
        _checked(key, tuple(DECISIONS), "결정 항목")
        result[key] = _checked(value.lower(), ANSWERS, f"결정 {key}")
    return result


def resolve_job(args, settings: AppSettings, profiles: ProfileManager) -> Job:
    """config.json (settings) < profile < --config file < flags."""
    file_cfg = {}
    if args.config:
        try:
            with open(args.config, encoding='utf-8') as f:
                file_cfg = json.load(f)
        except (OSError, ValueError) as e:
            raise UsageError(f"설정 파일 {args.config}을(를) 읽을 수 없습니다: {e}") from e
        unknown = set(file_cfg) - SETTING_KEYS - JOB_KEYS
        if unknown:
            raise UsageError(f"설정 파일의 알 수 없는 키: {', '.join(sorted(unknown))}")

    topics = None
    profile_name = args.profile or file_cfg.get('profile')
    if profile_name:
        try:
            profile = profiles.load_profile(profile_name)
        except FileNotFoundError as e:
            raise UsageError(f"프로파일 '{profile_name}'이(가) 없습니다 (bagcli profiles로 목록 확인)") from e
        settings = apply_profile(settings, profile)
        topics = list(profile.selected_topics)
    baseline_switches = sensor_switches(settings)
    baseline_camera_mode = settings.camera_mode

    settings = apply_settings(settings, {k: v for k, v in file_cfg.items() if k in SETTING_KEYS})
    if 'sensors' in file_cfg:
        settings = apply_settings(settings, {'sensors': parse_sensors(
            [f"{s}={'on' if on else 'off'}" for s, on in file_cfg['sensors'].items()])})
    if 'topics' in file_cfg:
        topics = list(file_cfg['topics'])
    decisions = parse_decisions([f"{k}={v}" for k, v in file_cfg.get('decisions', {}).items()])

    flags = {
        'output_path': args.output, 'session_name': args.session, 'split_mode': args.split,
        'split_size_gb': args.split_size_gb, 'split_time_minutes': args.split_minutes,
        'lidar_boom_mode': args.lidar_boom, 'lidar_cabin_mode': args.lidar_cabin,
        'camera_mode': args.camera, 'svo2_camera_serial': args.svo2_serial,
    }
    settings = apply_settings(settings, {k: v for k, v in flags.items() if v is not None})
    settings = apply_settings(settings, {'sensors': parse_sensors(args.sensor)})
    if args.yes:
        decisions = dict.fromkeys(DECISIONS, 'yes')
    if args.ask:
        decisions = dict.fromkeys(DECISIONS, 'ask')
    decisions.update(parse_decisions(args.decide))
    settings = replace(settings, output_path=os.path.expanduser(settings.output_path))

    return Job(
        settings=settings, profile=profile_name, topics=topics,
        baseline_switches=baseline_switches, baseline_camera_mode=baseline_camera_mode,
        add=list(file_cfg.get('add_topics', [])) + args.topic,
        exclude=list(file_cfg.get('exclude_topics', [])) + args.exclude,
        duration_s=float(args.duration if args.duration is not None else file_cfg.get('duration_s', 0)),
        decisions=decisions,
        measure=bool(file_cfg.get('measure', True)) and not args.no_measure,
    )


def select_topics(job: Job, known: List[Tuple[str, str]]) -> List[str]:
    """The ticked topics, the way the Recording tab ends up with them.

    A sensor switch or camera mode set differently from what the topic list was
    saved with ticks or unticks that sensor's topics, as flipping it in the GUI does.
    """
    mode = job.settings.camera_mode
    switches = job.switches
    if job.topics is None:
        ticked = set()
        for sensor, on in switches.items():
            if on:
                ticked |= switch_topics(sensor, known, mode)
    else:
        ticked = set(job.topics)
        for sensor, on in switches.items():
            if on == job.baseline_switches.get(sensor, on):
                continue
            if on:
                ticked |= switch_topics(sensor, known, mode)
            else:
                ticked = {name for name in ticked if sensor_of(name) != sensor}
        if mode != job.baseline_camera_mode:
            for sensor, on in switches.items():
                if sensor in CAMERAS and on:
                    images = switch_topics(sensor, known, 'bag') - switch_topics(sensor, known, 'svo2')
                    ticked = ticked | images if mode in BAG_IMAGE_MODES else ticked - images
    return sorted((ticked | set(job.add)) - set(job.exclude))


def describe_job(job: Job) -> List[str]:
    s = job.settings
    split = {'size': f"{s.split_size_gb:g} GB마다", 'time': f"{s.split_time_minutes}분마다",
             'none': "나누지 않음"}[s.split_mode]
    off = [sensor for sensor, on in job.switches.items() if not on]
    return [
        f"프로파일: {job.profile or '(없음)'}",
        f"저장 위치: {s.output_path}   세션 이름: {s.session_name}",
        f"bag 분할: {split}   라이다 boom/cabin: {s.lidar_boom_mode}/{s.lidar_cabin_mode}   "
        f"카메라: {s.camera_mode}" + (f" (SVO2 카메라 {s.svo2_camera_serial})" if s.svo2_camera_serial else ""),
        f"꺼진 센서: {', '.join(off) or '없음'}"
        + (f"   자동 정지: {fmt_elapsed(job.duration_s)} 후" if job.duration_s > 0 else ""),
    ]


def _cmdlines():
    for entry in os.listdir('/proc'):
        if entry.isdigit() and int(entry) != os.getpid():
            try:
                with open(f"/proc/{entry}/cmdline", 'rb') as f:
                    yield int(entry), [a.decode(errors='replace') for a in f.read().split(b'\0') if a]
            except OSError:
                continue


def find_gui() -> List[int]:
    """PIDs of the GUI (python3 .../ros2_bag_gui)."""
    return sorted(pid for pid, argv in _cmdlines()
                  if any(os.path.basename(a) == 'ros2_bag_gui' for a in argv[:2]))


def pid_alive(pid: int) -> bool:
    try:
        with open(f"/proc/{pid}/stat", encoding='utf-8') as f:
            return f.read().rsplit(')', 1)[1].split()[0] != 'Z'
    except (OSError, IndexError):
        return False


def read_state() -> Optional[Dict[str, str]]:
    """The recording a bagcli runs now; None if there is none (or it died)."""
    try:
        with open(STATE_FILE, encoding='utf-8') as f:
            state = json.load(f)
    except (OSError, ValueError):
        return None
    return state if pid_alive(int(state.get('pid', 0))) else None


def session_sizes(session: str, laz_bytes: Optional[int] = None) -> Tuple[int, int, int]:
    """(bag, LAZ, SVO2) bytes of a session folder."""
    def files_under(path):
        total = 0
        for root, _dirs, files in os.walk(path):
            for name in files:
                try:
                    total += os.path.getsize(os.path.join(root, name))
                except OSError:
                    pass
        return total
    bag = files_under(os.path.join(session, 'rosbag'))
    laz = laz_bytes if laz_bytes is not None else files_under(os.path.join(session, 'pointcloud'))
    svo2 = sum(os.path.getsize(p) for p in glob.glob(os.path.join(session, '*.svo2')))
    return bag, laz, svo2


def disk_line(path: str) -> str:
    probe = path
    while not os.path.exists(probe):
        probe = os.path.dirname(probe) or '/'
    usage = shutil.disk_usage(probe)
    free_gb = usage.free / 1024**3
    mark = " ⚠ 부족" if free_gb < DISK_LOW_GB else ""
    return (f"디스크 ({probe}): {free_gb:.1f} GB 남음 / {usage.total / 1024**3:.0f} GB "
            f"({usage.used * 100 // usage.total}% 사용){mark}")


def _ros():
    """Qt core loop, the GUI's ROS2 thread, and what it measures (imported only when needed)."""
    from PySide6.QtCore import QCoreApplication, QObject, Slot
    from ros2_bag_gui.ros2.ros2_thread import ROS2Thread

    class Ros(QObject):
        def __init__(self):
            super().__init__()
            self.topics: Optional[List[Dict[str, str]]] = None
            self.hz: Dict[str, float] = {}
            self.rates: Dict[str, float] = {}
            self.ros2 = ROS2Thread()
            self.ros2.topic_list_updated.connect(self._on_topics)
            self.ros2.hz_updated.connect(self._on_hz)
            self.ros2.rate_updated.connect(self._on_rates)
            self.ros2.error_occurred.connect(self._on_error)
            self.ros2.start()

        def discover(self, timeout_s: float) -> Optional[List[Dict[str, str]]]:
            self.topics = None
            self.ros2.request_discover_topics()
            wait(lambda: self.topics is not None, timeout_s)
            return self.topics

        @Slot(list)
        def _on_topics(self, topics):
            self.topics = topics

        @Slot(dict)
        def _on_hz(self, hz):
            self.hz.update(hz)

        @Slot(dict)
        def _on_rates(self, rates):
            self.rates.update(rates)

        @Slot(str)
        def _on_error(self, message):
            say(f"[ROS2] {message}")

    app = QCoreApplication.instance() or QCoreApplication(sys.argv[:1])
    return app, Ros()


def wait(done, timeout_s: float) -> bool:
    from ros2_bag_gui.responsive_wait import wait_responsive
    return wait_responsive(done, timeout_s)


class Stop:
    """Ctrl+C, SIGTERM and `bagcli stop`: a request the recording loop picks up."""
    requested = False
    reason = ""

    @classmethod
    def install(cls, stop_on_hangup: bool) -> None:
        def handler(signum, _frame):
            if not cls.requested:
                cls.requested = True
                cls.reason = signal.Signals(signum).name
        signal.signal(signal.SIGINT, handler)
        signal.signal(signal.SIGTERM, handler)
        if stop_on_hangup:
            signal.signal(signal.SIGHUP, handler)
        else:
            # Ignored, not handled: the recorders started from here inherit SIG_IGN,
            # so a dropped SSH connection does not end ros2 bag record either.
            signal.signal(signal.SIGHUP, signal.SIG_IGN)


def decide(key: str, job: Job, lines: List[str], dry_run: bool) -> bool:
    """One of the GUI's Start questions, answered as the job says (DECISIONS)."""
    say("", f"[확인] {DECISIONS[key]}?", *[f"  {line}" for line in lines])
    answer = job.decisions.get(key, DEFAULT_ANSWER)
    if dry_run:
        say(f"  -> (check) 녹화 때는 여기서 '{answer}'로 처리합니다 [{key}]")
        return True
    if answer != 'ask':
        say(f"  -> {'진행' if answer == 'yes' else '중단'} [{key}={answer}]")
        return answer == 'yes'
    if not sys.stdin.isatty():
        say(f"  -> 물어볼 터미널이 없어 중단합니다. --decide {key}=yes 또는 --yes로 미리 정하세요.")
        return False
    try:
        reply = input("  진행할까요? [y/N] ").strip().lower()
    except EOFError:
        reply = ''
    return reply in ('y', 'yes', 'ㅇ', '네', '예')


def prepare(job: Job, ros, dry_run: bool):
    """Everything the Recording tab does before Start: a RecordingConfig, or None to stop here."""
    from ros2_bag_gui.ros2.bag_process import find_other_recorders
    from ros2_bag_gui.ros2.recorder import RecordingConfig, start_plan, unloadable_types

    s = job.settings
    say(*describe_job(job))

    gui = find_gui()
    if gui and not decide('gui_running', job, [
            f"GUI pid {', '.join(map(str, gui))}. GUI가 따로 녹화하면 같은 데이터를 두 번 받고, "
            "ZED 카메라는 한 프로그램만 열 수 있습니다."], dry_run):
        return None

    try:
        os.makedirs(s.output_path, exist_ok=True)
        free_bytes = shutil.disk_usage(s.output_path).free
    except OSError as e:
        say(f"[오류] 저장 위치를 쓸 수 없습니다: {s.output_path}: {e}")
        return None
    if not os.access(s.output_path, os.W_OK):
        say(f"[오류] 저장 위치에 쓰기 권한이 없습니다: {s.output_path}")
        return None
    say(disk_line(s.output_path))
    free_gb = free_bytes / 1024**3
    if free_gb < DISK_STOP_GB:
        say(f"[오류] 남은 용량 {free_gb:.1f} GB: {DISK_STOP_GB} GB 미만에서는 녹화하지 않습니다.")
        return None
    if free_gb < DISK_CRITICAL_GB and not decide('low_disk', job, [
            f"{free_gb:.1f} GB 남음. {DISK_STOP_GB} GB 미만이 되면 자동으로 멈춥니다."], dry_run):
        return None

    say("", "ROS2 연결 중...")
    if not wait(lambda: ros.ros2.is_connected, 15):
        say("[오류] ROS2 노드를 만들지 못했습니다.")
        return None
    wait(lambda: False, 2.0)  # DDS discovery: the graph fills in over the first seconds
    discovered = ros.discover(10)
    if discovered is None:
        say("[오류] 토픽 목록을 받지 못했습니다.")
        return None
    types = {t['name']: t['type'] for t in discovered}
    selected = select_topics(job, list(types.items()))
    missing = [name for name in selected if name not in types]
    svo2_wanted = s.camera_mode in ('svo2', 'both') and any(job.cameras.values())
    say(f"토픽 {len(types)}개 발견, 녹화 대상 {len(selected)}개 (지금 없음 {len(missing)}개)")
    if not selected and not svo2_wanted:
        say("[오류] 녹화할 토픽이 없습니다. --profile, --topic, 또는 카메라 svo2 모드를 지정하세요.")
        return None

    if missing and not decide('missing_topics', job, missing, dry_run):
        return None

    topics = [{'name': name, 'type': types.get(name, 'unknown')} for name in selected]
    unloadable = unloadable_types(topics)
    if unloadable:
        if not decide('unloadable_types', job, [
                f"{name}  [{type_name}]" for name, type_name in sorted(unloadable.items())] + [
                "남겨두면 ros2 bag record가 다른 토픽 구독도 놓칩니다. 이 타입이 정의된 "
                "워크스페이스(~/hr35/install/setup.bash 등)를 source하고 실행하세요."], dry_run):
            return None
        topics = [t for t in topics if t['name'] not in unloadable]
        selected = [n for n in selected if n not in unloadable]

    if job.measure:
        present = [n for n in selected if n in types]
        say(f"토픽 {len(present)}개 전송률 측정 중 (약 6초)...")
        ros.ros2.set_hz_topics(present)
        wait(lambda: all(n in ros.hz for n in present), 10)
        ros.ros2.set_hz_topics([])
    gb_h = {t: rate * 3600 / 1e9 for t, rate in ros.rates.items() if rate > 0}
    report = start_report(start_plan(selected, job.lidar_modes, s.camera_mode, job.cameras),
                          gb_h, free_bytes)
    say("", *describe_start(report))
    silent = [n for n in selected if n in types and job.measure and not ros.hz.get(n)]
    if silent:
        say(f"측정 중 메시지가 없던 토픽 {len(silent)}개: {', '.join(silent)}")
    if report.worth_asking and not decide('size_check', job, ["위 용량·중복 내용 참고"], dry_run):
        return None

    stray = find_other_recorders()
    if stray and not decide('other_recorder', job, [
            f"pid {', '.join(map(str, stray))}. 죽은 GUI가 남긴 것이면: pkill -INT -f \"ros2 bag record\""],
            dry_run):
        return None

    split_bytes = int(s.split_size_gb * 1024**3) if s.split_mode == 'size' else 0
    split_seconds = s.split_time_minutes * 60 if s.split_mode == 'time' else 0
    return RecordingConfig(
        topics=topics, output_path=s.output_path, session_name=s.session_name,
        max_bagfile_size=split_bytes, max_bag_duration=split_seconds,
        lidar_modes=job.lidar_modes, camera_mode=s.camera_mode,
        svo2_camera_serial=s.svo2_camera_serial, cameras=job.cameras,
    )


def cmd_status(_args) -> int:
    s = SettingsManager().settings
    say("[GUI 설정 ~/.ros2_bag_gui/config.json]",
        f"저장 위치: {s.output_path}   세션 이름: {s.session_name}",
        f"라이다 boom/cabin: {s.lidar_boom_mode}/{s.lidar_cabin_mode}   카메라: {s.camera_mode}   "
        f"꺼진 센서: {', '.join(k for k, on in sensor_switches(s).items() if not on) or '없음'}",
        disk_line(s.output_path), "")
    from ros2_bag_gui.ros2.bag_process import find_other_recorders
    gui = find_gui()
    say(f"GUI(baggui): {'실행 중 pid ' + ', '.join(map(str, gui)) if gui else '꺼짐'}")
    state = read_state()
    if state:
        started = datetime.fromisoformat(state['started'])
        bag, laz, svo2 = session_sizes(state['session'])
        say(f"bagcli 녹화 중: pid {state['pid']}, {fmt_elapsed((datetime.now() - started).total_seconds())} 경과",
            f"  세션: {state['session']}",
            f"  bag {fmt_size(bag)} | LAZ {fmt_size(laz)} | SVO2 {fmt_size(svo2)}",
            f"  {disk_line(state['session'])}")
    else:
        say("bagcli 녹화: 없음")
    stray = find_other_recorders()
    say(f"ros2 bag record 프로세스: {', '.join(map(str, stray)) if stray else '없음'}")
    return EXIT_OK


def cmd_profiles(args) -> int:
    manager = ProfileManager()
    if args.show:
        try:
            p = manager.load_profile(args.show)
        except FileNotFoundError:
            say(f"[오류] 프로파일 '{args.show}'이(가) 없습니다.")
            return EXIT_FAILED
        say(f"{p.name}: 라이다 boom/cabin {p.lidar_boom_mode}/{p.lidar_cabin_mode}, 카메라 {p.camera_mode}, "
            f"센서 {p.sensors}, 토픽 {len(p.selected_topics)}개", *[f"  {t}" for t in p.selected_topics])
        return EXIT_OK
    names = manager.list_profiles()
    if not names:
        say(f"저장된 프로파일이 없습니다 ({manager.profiles_dir}).")
    for name in names:
        try:
            p = manager.load_profile(name)
        except (OSError, ValueError, TypeError) as e:
            say(f"  {name}: 읽을 수 없음 ({e})")
            continue
        off = [k for k, on in (p.sensors or {}).items() if not on]
        say(f"  {name}: 토픽 {len(p.selected_topics)}개, 라이다 {p.lidar_boom_mode}/{p.lidar_cabin_mode}, "
            f"카메라 {p.camera_mode}, 꺼진 센서 {', '.join(off) or '없음'}, 수정 {p.updated_at[:16]}")
    return EXIT_OK


def cmd_check(args) -> int:
    job = resolve_job(args, SettingsManager().settings, ProfileManager())
    _app, ros = _ros()
    try:
        config = prepare(job, ros, dry_run=True)
        if config is not None and args.verbose:
            say("", "녹화 대상 토픽:")
            for t in config.topics:
                hz = ros.hz.get(t['name'])
                rate = ros.rates.get(t['name'], 0.0) * 3600 / 1e9
                say(f"  {t['name']:<60} {('%.1f Hz' % hz) if hz else '-':>9}  {rate:6.2f} GB/h")
        say("", "check 끝: 녹화는 하지 않았습니다." if config else "check 끝: 위 오류로 시작할 수 없습니다.")
        return EXIT_OK if config else EXIT_FAILED
    finally:
        ros.ros2.stop()


def cmd_record(args) -> int:
    job = resolve_job(args, SettingsManager().settings, ProfileManager())
    running = read_state()
    if running:
        say(f"[오류] bagcli가 이미 녹화 중입니다 (pid {running['pid']}, {running['session']}). bagcli stop으로 먼저 멈추세요.")
        return EXIT_FAILED
    Stop.install(args.stop_on_hangup)
    from ros2_bag_gui.ros2.recorder import Recorder

    _app, ros = _ros()
    recorder = Recorder()
    recorder.error_occurred.connect(lambda m: say(f"[오류] {m}"))
    recorder.warning_occurred.connect(lambda m: say(f"[경고] {m}"))
    try:
        config = prepare(job, ros, dry_run=False)
        if config is None or Stop.requested:
            say("녹화를 시작하지 않았습니다.")
            return EXIT_ABORTED
        node = ros.ros2.node
        say("", "녹화 시작 중...")
        started = recorder.start_recording(config, node)
        if not started and recorder.busy_svo_drivers:
            if not decide('busy_zed', job, recorder.busy_svo_drivers, dry_run=False):
                return EXIT_ABORTED
            failures = recorder.stop_driver_svo2(recorder.busy_svo_drivers, node)
            if failures:
                say(*[f"[오류] {f}" for f in failures])
                return EXIT_FAILED
            started = recorder.start_recording(config, node)
        if not started:
            return EXIT_FAILED
        ros.ros2.set_hz_active(False)
        return _record_loop(job, ros, recorder, args.status_every)
    finally:
        recorder.close_cameras()
        ros.ros2.stop()


def _record_loop(job: Job, ros, recorder, status_every: float) -> int:
    session = recorder.session_path
    with open(STATE_FILE, 'w', encoding='utf-8') as f:
        json.dump({'pid': os.getpid(), 'session': session, 'started': datetime.now().isoformat(),
                   'profile': job.profile}, f)
    try:
        say(f"녹화 중: {session}",
            f"bag 토픽 {len(recorder.last_bag_topics)}개. 멈추려면 Ctrl+C 또는 다른 터미널에서 bagcli stop"
            + ("" if signal.getsignal(signal.SIGHUP) is not signal.SIG_IGN
               else ". SSH가 끊겨도 녹화는 계속됩니다(bagcli status로 확인)."))
        t0 = last_print = time.monotonic()
        last_total, warned, forced = 0, set(), None
        while recorder.is_recording and not Stop.requested:
            wait(lambda: Stop.requested or not recorder.is_recording, 1.0)
            if not recorder.is_recording or Stop.requested:
                break
            recorder.check_health()
            now = time.monotonic()
            free_gb = shutil.disk_usage(session).free / 1024**3
            if free_gb < DISK_STOP_GB:
                forced = (f"Recording was stopped automatically: less than {DISK_STOP_GB} GB free "
                          "on the output disk.")
                say(f"[경고] 남은 용량 {free_gb:.1f} GB: 자동으로 멈춥니다.")
                break
            for limit in (DISK_CRITICAL_GB, DISK_LOW_GB):
                if free_gb < limit and limit not in warned:
                    warned.add(limit)
                    say(f"[경고] 남은 용량 {free_gb:.1f} GB ({limit} GB 미만). {DISK_STOP_GB} GB 미만에서 자동 정지.")
            if job.duration_s > 0 and now - t0 >= job.duration_s:
                say(f"정한 시간({fmt_elapsed(job.duration_s)})이 지나 멈춥니다.")
                break
            if now - last_print >= status_every:
                bag, laz, svo2 = session_sizes(session, recorder.laz_bytes)
                total = bag + laz + svo2
                gb_h = (total - last_total) / (now - last_print) * 3600 / 1e9
                left = f", 약 {free_gb / gb_h:.1f}시간분" if gb_h > 0.1 else ""
                say(f"[{fmt_elapsed(now - t0)}] bag {fmt_size(bag)} | LAZ {fmt_size(laz)} | "
                    f"SVO2 {fmt_size(svo2)} | {gb_h:.1f} GB/h | 남은 디스크 {free_gb:.1f} GB{left}")
                last_total, last_print = total, now

        if not recorder.is_recording:
            say("[오류] 녹화가 스스로 끝났습니다. 위 오류를 확인하세요.")
            _summary(ros, recorder, session)
            return EXIT_FAILED
        if Stop.requested:
            say(f"정지 요청({Stop.reason}).")
        say("정지 중... (bag·LAZ·SVO2 파일을 닫습니다. 최대 1분 걸릴 수 있습니다)")
        recorder.stop_recording(ros.ros2.node, forced)
        _summary(ros, recorder, session)
        return EXIT_FAILED if forced or recorder.driver_stop_failures else EXIT_OK
    finally:
        try:
            os.remove(STATE_FILE)
        except OSError:
            pass


def _summary(ros, recorder, session: str) -> None:
    bag, laz, svo2 = session_sizes(session)
    say("", f"저장됨: {session}",
        f"길이 {fmt_elapsed(recorder.last_duration_s)} | bag {fmt_size(bag)} | LAZ {fmt_size(laz)} | SVO2 {fmt_size(svo2)}")
    topics = recorder.last_bag_topics
    if not topics:
        return
    counts = recorder.last_bag_counts
    if counts is None:
        say("[경고] bag에 metadata.yaml이 없어 메시지 수를 모릅니다: "
            f"ros2 bag reindex -s sqlite3 {os.path.join(session, 'rosbag')}")
        return
    say(f"bag 메시지 {sum(counts.values())}개, 토픽 {len(topics)}개")
    empty = sorted(t for t in topics if not counts.get(t))
    if empty:
        say(f"[경고] 메시지가 하나도 없는 토픽: {', '.join(empty)}")
    slow = slower_than_measured(counts, ros.hz, recorder.last_duration_s)
    if slow:
        say(f"[경고] 시작 전 측정보다 느리게 녹화됨(도중 손실): {', '.join(slow)}")


def cmd_stop(args) -> int:
    state = read_state()
    if state is None:
        say("bagcli 녹화가 없습니다.")
        return EXIT_FAILED
    pid = int(state['pid'])
    say(f"pid {pid} 정지 요청: {state['session']}")
    os.kill(pid, signal.SIGINT)
    deadline = time.monotonic() + args.timeout
    while pid_alive(pid) and time.monotonic() < deadline:
        time.sleep(0.5)
    if pid_alive(pid):
        say(f"[경고] {args.timeout:.0f}초 안에 끝나지 않았습니다. 녹화 쪽 터미널이나 로그를 확인하세요.")
        return EXIT_FAILED
    bag, laz, svo2 = session_sizes(state['session'])
    say(f"멈춤. bag {fmt_size(bag)} | LAZ {fmt_size(laz)} | SVO2 {fmt_size(svo2)}")
    return EXIT_OK


GUIDE = f"""\
bagcli - baggui(ros2_bag_gui)의 녹화를 창 없이 SSH 터미널에서 실행합니다.
녹화는 GUI와 같은 코드가 하므로 bag, LAZ, SVO2, sync_info.json이 GUI 녹화와 같은 형식으로 저장됩니다.

[명령]
  bagcli status              설정, 남은 디스크, 지금 도는 녹화(GUI/bagcli/ros2 bag record)
  bagcli profiles            GUI에 저장한 프로파일 목록 (--show 이름: 토픽까지)
  bagcli check  [옵션]      시작 전 확인만 하고 녹화하지 않음 (-v: 토픽별 Hz, GB/h)
  bagcli record [옵션]      녹화 (Ctrl+C, bagcli stop, -d 초 로 멈춤)
  bagcli stop                다른 창/세션에서 돌고 있는 bagcli 녹화를 멈춤
  bagcli help [명령]        이 설명 / 명령별 전체 옵션 (예: bagcli help record)

[보통 순서 - 윈도우에서]
  ssh kimm@orin2
  tmux new -s rec                         # 다시 붙기: tmux attach -t rec
  bagcli status                           # 디스크·다른 녹화 확인
  bagcli check  -p 20261127               # 빠진 토픽, 예상 용량 확인
  bagcli record -p 20261127 -s trenching_test_2
  (끝내기) Ctrl+C  또는 다른 창에서  bagcli stop

[녹화 중 화면]
  5초마다(--status-every) 경과 시간, bag/LAZ/SVO2 크기, GB/h, 남은 디스크와 약 몇 시간분인지.
  남은 용량 {DISK_LOW_GB} GB, {DISK_CRITICAL_GB} GB 미만에서 경고, {DISK_STOP_GB} GB 미만이면 자동 정지(GUI와 같음).
  정지하면 저장 경로, 크기, bag 메시지 수, 메시지 0개인 토픽, 시작 전보다 느리게 녹화된 토픽.

[SSH가 끊기면]
  녹화는 계속됩니다(ros2 bag record까지 SIGHUP 무시). 다시 접속해서 bagcli status 로 확인하고
  bagcli stop 으로 멈추세요. 끊기면 멈추게 하려면 record에 --stop-on-hangup.
  bagcli는 한 번에 하나만 녹화합니다(상태 파일 {STATE_FILE}).

[설정이 정해지는 순서]  (뒤에 오는 것이 이김)
  1. GUI 설정 ~/.ros2_bag_gui/config.json (저장 위치, 모드, 센서 스위치)
  2. -p 프로파일 (GUI Load Profile처럼: 저장 위치는 바꾸지 않음)
  3. -c 설정.json
  4. 명령줄 플래그
  프로파일이 없으면 GUI처럼 켜진 센서의 기본 토픽이 선택됩니다.

[자주 쓰는 옵션]  (check/record 공통)
  -p 프로파일   -s 세션이름   -o 저장위치
  --camera bag|svo2|both      --lidar-boom / --lidar-cabin bag|laz|both
  --sensor lidar_cabin=off     (lidar_boom, lidar_cabin, camera_boom, camera_cabin; 여러 번)
  -t 토픽 추가   -x 토픽 제외   (여러 번)
  --split size|time|none  --split-size-gb 3  --split-minutes 30
  -d 600  600초 녹화 후 자동 정지     --no-measure  시작 전 전송률 측정(약 6초) 생략
  센서 스위치나 카메라 모드를 프로파일과 다르게 주면 GUI에서 바꾼 것처럼 그 센서의 토픽이
  선택/해제됩니다.

[시작 전 확인(GUI 대화상자)]
  기본은 묻지 않고 진행(yes)합니다. 확인 내용은 화면에 그대로 찍힙니다.
  멈추게 하려면 --decide 항목=no, 물어보게 하려면 --decide 항목=ask 또는 --ask(전부 물음, y/N).
  물을 터미널이 없으면(ssh orin2 "bagcli record ...") ask는 중단으로 처리합니다.
  설정.json의 "decisions"에 항목별로 넣어도 됩니다. (남은 용량 1 GB 미만은 항상 거부)
{chr(10).join(f"    {k:<17} {v}" for k, v in DECISIONS.items())}

[설정.json 예] (-c 파일)  config.json 키 + profile/topics/add_topics/exclude_topics/sensors/
                                 duration_s/decisions/measure
  {{
    "profile": "20261127",
    "output_path": "/home/kimm/experi_data/20261204_test",
    "session_name": "trenching",
    "camera_mode": "svo2",
    "sensors": {{"lidar_cabin": false}},
    "exclude_topics": ["/lidar_boom/imu_packets"],
    "duration_s": 600,
    "decisions": {{"gui_running": "yes", "missing_topics": "yes", "size_check": "yes"}}
  }}
  파일로 넣기:  bagcli check -c ~/rec.json   확인 후   bagcli record -c ~/rec.json

[주의]
  - GUI(baggui)를 같이 켜 두면 매번 확인을 묻습니다. GUI가 ZED 카메라를 직접 열고 있으면
    SVO2 녹화가 충돌할 수 있으니 SSH로만 쓸 때는 GUI를 끄세요.
  - ssh로 바로 명령만 실행해도(ssh orin2 bagcli status) baggui와 같은 ROS 환경
    (ROS_DOMAIN_ID=7, CycloneDDS, ~/hr35 overlay)을 스스로 설정합니다.
  - 로그: ~/.ros2_bag_gui/logs/session_*_cli.log

[종료 코드]  0 정상, 1 실패(녹화가 스스로 끝남, 자동 정지 등), 2 시작 안 함(확인에서 중단, 설정 오류)
"""


def cmd_help(args) -> int:
    if args.command_name:
        try:
            build_parser().parse_args([args.command_name, '--help'])
        except SystemExit:
            pass
        return EXIT_OK
    print(GUIDE)
    return EXIT_OK


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog='bagcli', description="ros2_bag_gui의 녹화를 창 없이(SSH, tmux) 실행합니다.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="결정 항목(--decide KEY=ask|yes|no):\n"
               + "\n".join(f"  {k:<17} {v}" for k, v in DECISIONS.items()))
    sub = parser.add_subparsers(dest='command', required=True)
    p = sub.add_parser('help', help="사용 설명서 (예시, 확인 항목, 설정 파일); help 명령 = 그 명령의 전체 옵션")
    p.add_argument('command_name', nargs='?', choices=('status', 'profiles', 'check', 'record', 'stop'),
                   metavar='명령')
    sub.add_parser('status', help="설정, 남은 디스크, 지금 도는 녹화")
    p = sub.add_parser('profiles', help="저장된 프로파일 목록")
    p.add_argument('--show', metavar='NAME', help="프로파일 하나의 토픽까지 보기")
    p = sub.add_parser('stop', help="다른 bagcli가 하는 녹화를 멈춤")
    p.add_argument('--timeout', type=float, default=120.0, help="끝나기를 기다릴 초 (기본 120)")

    for name, help_text in (('check', "시작 전 확인만 하고 녹화하지 않음"), ('record', "녹화")):
        p = sub.add_parser(name, help=help_text, epilog=parser.epilog,
                           formatter_class=argparse.RawDescriptionHelpFormatter)
        p.add_argument('-p', '--profile', help="GUI에 저장한 프로파일 이름")
        p.add_argument('-c', '--config', help="설정 JSON (config.json 키 + profile/topics/decisions 등)")
        p.add_argument('-o', '--output', help="저장 위치")
        p.add_argument('-s', '--session', help="세션 이름")
        p.add_argument('--split', choices=MODES['split'])
        p.add_argument('--split-size-gb', type=float)
        p.add_argument('--split-minutes', type=int)
        p.add_argument('--lidar-boom', choices=MODES['lidar'])
        p.add_argument('--lidar-cabin', choices=MODES['lidar'])
        p.add_argument('--camera', choices=MODES['camera'])
        p.add_argument('--svo2-serial', help="SVO2로 직접 열 ZED 시리얼 (\"\" = 자동)")
        p.add_argument('--sensor', action='append', default=[], metavar='NAME=on|off',
                       help=f"센서 스위치 ({', '.join(SENSORS)}), 여러 번 가능")
        p.add_argument('-t', '--topic', action='append', default=[], help="토픽 추가, 여러 번 가능")
        p.add_argument('-x', '--exclude', action='append', default=[], help="토픽 제외, 여러 번 가능")
        p.add_argument('--no-measure', action='store_true', help="시작 전 전송률(용량) 측정 생략")
        p.add_argument('-y', '--yes', action='store_true',
                       help="모든 확인에 yes (기본값. 설정 파일의 decisions를 덮어씁니다)")
        p.add_argument('--ask', action='store_true', help="모든 확인을 터미널에서 물음 (y/N)")
        p.add_argument('--decide', action='append', default=[], metavar='KEY=ask|yes|no')
        p.add_argument('-d', '--duration', type=float, help="이 초만큼 녹화하고 자동 정지")
        if name == 'check':
            p.add_argument('-v', '--verbose', action='store_true', help="토픽별 Hz, GB/h 표")
        else:
            p.add_argument('--status-every', type=float, default=5.0, help="상태 줄 간격 초 (기본 5)")
            p.add_argument('--stop-on-hangup', action='store_true',
                           help="SSH가 끊기면 멈춤 (기본: 끊겨도 계속 녹화)")
    return parser


COMMANDS = {'help': cmd_help, 'status': cmd_status, 'profiles': cmd_profiles, 'check': cmd_check,
            'record': cmd_record, 'stop': cmd_stop}


def main(argv: Optional[List[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    setup_logging(console_level=logging.CRITICAL + 1, session_name='cli')  # recorder messages arrive by signal
    cleanup_old_logs()
    logger.info("bagcli %s", " ".join(sys.argv[1:] if argv is None else argv))
    try:
        return COMMANDS[args.command](args)
    except UsageError as e:
        say(f"[오류] {e}")
        return EXIT_ABORTED


if __name__ == '__main__':
    sys.exit(main())
