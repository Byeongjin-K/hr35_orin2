"""Settings resolution, topic selection and decisions of the terminal recorder."""
import json

import pytest

from ros2_bag_gui import cli
from ros2_bag_gui.config.profiles import ProfileManager, RecordingProfile
from ros2_bag_gui.config.settings import AppSettings

KNOWN = [
    ('/kine_data', 'msg_excavator_kine_interface/msg/KineMsg'),
    ('/lidar_boom/points', 'sensor_msgs/msg/PointCloud2'),
    ('/lidar_boom/imu', 'sensor_msgs/msg/Imu'),
    ('/lidar_boom/lidar_packets', 'ouster_sensor_msgs/msg/PacketMsg'),
    ('/lidar_cabin/points', 'sensor_msgs/msg/PointCloud2'),
    ('/zedx_boom/zed_node/imu/data', 'sensor_msgs/msg/Imu'),
    ('/zedx_boom/zed_node/left/image_rect_color/compressed', 'sensor_msgs/msg/CompressedImage'),
]


def args_for(*argv):
    return cli.build_parser().parse_args(['check', *argv])


@pytest.fixture
def profiles(tmp_path):
    manager = ProfileManager(str(tmp_path / 'profiles'))
    manager.save_profile(RecordingProfile(
        name='field', selected_topics=['/kine_data', '/lidar_boom/points', '/lidar_cabin/points'],
        save_path='/elsewhere', session_name_template='dig', lidar_boom_mode='laz',
        camera_mode='svo2', split_mode='time', split_time_minutes=10,
        sensors={'lidar_boom': True, 'lidar_cabin': True, 'camera_boom': True, 'camera_cabin': True}))
    return manager


def test_precedence_settings_profile_file_flags(tmp_path, profiles):
    config = tmp_path / 'job.json'
    config.write_text(json.dumps({'profile': 'field', 'session_name': 'from_file',
                                  'camera_mode': 'bag', 'decisions': {'missing_topics': 'yes'}}))
    job = cli.resolve_job(args_for('-c', str(config), '--camera', 'both'),
                          AppSettings(output_path='/data'), profiles)

    assert job.settings.output_path == '/data'          # a profile never moves the output path
    assert job.settings.split_mode == 'time' and job.settings.split_time_minutes == 10
    assert job.settings.lidar_boom_mode == 'laz'
    assert job.settings.session_name == 'from_file'     # file over profile
    assert job.settings.camera_mode == 'both'           # flag over file
    assert job.baseline_camera_mode == 'svo2'           # what the profile's topics were saved with
    assert job.decisions == {'missing_topics': 'yes'}


def test_yes_answers_every_decision_and_decide_overrides(profiles):
    job = cli.resolve_job(args_for('--yes', '--decide', 'busy_zed=no'), AppSettings(), profiles)
    assert job.decisions['size_check'] == 'yes'
    assert job.decisions['busy_zed'] == 'no'


@pytest.mark.parametrize('argv', [
    ['--decide', 'size_check=maybe'],
    ['--decide', 'nonsense=yes'],
    ['--sensor', 'lidar_roof=on'],
    ['--profile', 'absent'],
])
def test_bad_input_is_a_usage_error(argv, profiles):
    with pytest.raises(cli.UsageError):
        cli.resolve_job(args_for(*argv), AppSettings(), profiles)


def test_unknown_config_key_is_a_usage_error(tmp_path, profiles):
    config = tmp_path / 'job.json'
    config.write_text(json.dumps({'output': '/typo'}))
    with pytest.raises(cli.UsageError):
        cli.resolve_job(args_for('-c', str(config)), AppSettings(), profiles)


def test_profile_topics_with_add_and_exclude(profiles):
    job = cli.resolve_job(args_for('-p', 'field', '-t', '/extra', '-x', '/kine_data'),
                          AppSettings(), profiles)
    assert cli.select_topics(job, KNOWN) == ['/extra', '/lidar_boom/points', '/lidar_cabin/points']


def test_sensor_switched_off_unticks_its_topics(profiles):
    job = cli.resolve_job(args_for('-p', 'field', '--sensor', 'lidar_cabin=off'), AppSettings(), profiles)
    assert '/lidar_cabin/points' not in cli.select_topics(job, KNOWN)
    assert job.cameras == {'boom': True, 'cabin': True}


def test_camera_mode_changed_to_bag_ticks_camera_images(profiles):
    job = cli.resolve_job(args_for('-p', 'field', '--camera', 'bag'), AppSettings(), profiles)
    assert '/zedx_boom/zed_node/left/image_rect_color/compressed' in cli.select_topics(job, KNOWN)


def test_without_profile_the_switched_on_sensors_tick_their_topics(profiles):
    settings = AppSettings(lidar_cabin_enabled=False, camera_boom_enabled=False,
                           camera_cabin_enabled=False)
    job = cli.resolve_job(args_for(), settings, profiles)
    assert cli.select_topics(job, KNOWN) == ['/lidar_boom/imu', '/lidar_boom/points']


@pytest.mark.parametrize('answer, expected', [('yes', True), ('no', False)])
def test_decision_answered_in_advance(answer, expected, profiles):
    job = cli.resolve_job(args_for('--decide', f'size_check={answer}'), AppSettings(), profiles)
    assert cli.decide('size_check', job, [], dry_run=False) is expected


def test_unanswered_decision_goes_ahead_without_asking(monkeypatch, profiles):
    monkeypatch.setattr('builtins.input', lambda _prompt: pytest.fail("asked on the terminal"))
    job = cli.resolve_job(args_for(), AppSettings(), profiles)
    assert cli.decide('size_check', job, [], dry_run=False) is True


def test_ask_without_a_terminal_is_no(monkeypatch, profiles):
    monkeypatch.setattr('sys.stdin.isatty', lambda: False)
    job = cli.resolve_job(args_for('--ask', '--decide', 'busy_zed=yes'), AppSettings(), profiles)
    assert cli.decide('size_check', job, [], dry_run=False) is False
    assert cli.decide('busy_zed', job, [], dry_run=False) is True
    assert cli.decide('size_check', job, [], dry_run=True) is True
