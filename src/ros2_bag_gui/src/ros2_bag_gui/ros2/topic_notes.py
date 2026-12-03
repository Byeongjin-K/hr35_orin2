"""Topics that hold the same data as another one, and what a recording costs on disk."""
import re
from dataclasses import dataclass
from typing import Final, Iterable, Mapping

# Measured on this robot (2026-10-22/23), per hour: the LAZ of one lidar, the SVO2 of one camera.
LAZ_GB_PER_HOUR: Final = 5.3
SVO2_GB_PER_HOUR: Final = 6.5
HEAVY_GB_PER_HOUR: Final = 5.0     # one such topic is worth a question at Start
NOTABLE_GB_PER_HOUR: Final = 1.0   # listed in that question
# Below this share of the rate measured before Start, a topic is reported as slow
SLOW_TOPIC_SHARE: Final = 0.6
SLOW_TOPIC_MIN_HZ: Final = 1.0     # rates below this are too uneven to judge
SLOW_TOPIC_MIN_S: Final = 5.0      # a recording shorter than this is too short to tell a rate from
HEAVY_TYPES: Final = frozenset({
    'sensor_msgs/msg/Image',
    'sensor_msgs/msg/CompressedImage',
    'sensor_msgs/msg/PointCloud2',
    'stereo_msgs/msg/DisparityImage',
    'grid_map_msgs/msg/GridMap',
    'ouster_sensor_msgs/msg/PacketMsg',
    'nav_msgs/msg/Path',
})

_TRANSPORTS: Final = r'(?:/(?:compressed|compressedDepth|theora|zstd))?'
_ZED_STREAM: Final = re.compile(
    r'^(?P<camera>/zedx_[^/]+/[^/]+)/(?P<stream>[a-z_]+)/'
    rf'(?P<kind>image_[a-z_]+|depth_registered|disparity_image|cloud_registered){_TRANSPORTS}$')
_TRANSPORT: Final = re.compile(r'^(?P<raw>.+)/(?:compressed|compressedDepth|theora|zstd)$')
_PACKETS: Final = re.compile(r'^(?P<lidar>/lidar_[^/]+|/ouster)/(?P<data>lidar|imu)_packets$')
_DECODED: Final = {'lidar': 'points', 'imu': 'imu'}
# The form kept when the same images come several times
_KEPT_FIRST: Final = ('/image_rect_color/compressed', '/image_rect_color', '/depth/depth_registered')


def gb_per_hour(bytes_per_second: float) -> float:
    return bytes_per_second * 3600 / 1e9


def _zed_group(stream: str) -> str | None:
    """ZED streams of one picture: rgb is left, *_gray and *_raw are left or right again."""
    if stream.startswith(('left', 'rgb', 'stereo')):
        return 'left'
    if stream.startswith('right'):
        return 'right'
    if stream in ('depth', 'disparity', 'point_cloud'):
        return 'depth'
    return None


def _kept_first(name: str) -> tuple[int, int, str]:
    rank = next((i for i, suffix in enumerate(_KEPT_FIRST) if name.endswith(suffix)), len(_KEPT_FIRST))
    stream_rank = 0 if re.search(r'/(left|right|depth)/', name) else 1
    return (rank, stream_rank, name)


def duplicates(names: Iterable[str]) -> dict[str, str]:
    """Each topic that holds the data of another one of these topics again, mapped to that one."""
    present = set(names)
    found: dict[str, str] = {}
    zed_groups: dict[tuple[str, str], list[str]] = {}
    for name in sorted(present):
        if packets := _PACKETS.match(name):
            decoded = f"{packets['lidar']}/{_DECODED[packets['data']]}"
            if decoded in present:
                found[name] = decoded
        elif zed := _ZED_STREAM.match(name):
            group = _zed_group(zed['stream'])
            if group is not None:
                zed_groups.setdefault((zed['camera'], group), []).append(name)
        elif (transport := _TRANSPORT.match(name)) and transport['raw'] in present:
            found[transport['raw']] = name
    for members in zed_groups.values():
        kept, *others = sorted(members, key=_kept_first)
        found.update({name: kept for name in others})
    return found


@dataclass(frozen=True, slots=True)
class StartPlan:
    """What a Start is about to record."""

    bag_topics: tuple[str, ...]
    laz_and_bag: tuple[str, ...]  # lidar topics that go to LAZ and into the bag ('both')
    laz_lidars: int
    svo2_cameras: int


@dataclass(frozen=True, slots=True)
class StartReport:
    heavy: tuple[tuple[str, float], ...]  # bag topics of NOTABLE_GB_PER_HOUR or more, biggest first
    bag_gb_per_hour: float                # the measured topics going into the bag
    side_gb_per_hour: float               # LAZ and SVO2 beside the bag, estimated
    duplicates: tuple[tuple[str, str], ...]
    laz_and_bag: tuple[str, ...]
    hours_left: float | None              # until the disk is full; None if nothing is measured

    @property
    def worth_asking(self) -> bool:
        return bool(self.duplicates or self.laz_and_bag) or any(
            size >= HEAVY_GB_PER_HOUR for _topic, size in self.heavy)


def start_report(plan: StartPlan, measured_gb_per_hour: Mapping[str, float], free_bytes: int) -> StartReport:
    """What a recording will put on the disk per hour, from the rates measured before Start."""
    sizes = {topic: measured_gb_per_hour.get(topic, 0.0) for topic in plan.bag_topics}
    heavy = sorted(((t, s) for t, s in sizes.items() if s >= NOTABLE_GB_PER_HOUR), key=lambda ts: -ts[1])
    bag = sum(sizes.values())
    side = plan.laz_lidars * LAZ_GB_PER_HOUR + plan.svo2_cameras * SVO2_GB_PER_HOUR
    total = bag + side
    return StartReport(
        heavy=tuple(heavy), bag_gb_per_hour=bag, side_gb_per_hour=side,
        duplicates=tuple(sorted(duplicates(plan.bag_topics).items())),
        laz_and_bag=plan.laz_and_bag,
        hours_left=free_bytes / (total * 1e9) if total > 0 else None,
    )


def describe_start(report: StartReport) -> list[str]:
    """The lines of the Start question (GUI) and of the terminal recorder's plan."""
    lines = []
    if report.heavy:
        lines.append("bag에 들어갈 큰 토픽 (Start 전 측정, 시간당):")
        lines += [f"  {topic}   {size:.1f} GB/h{'  ⚠' if size >= HEAVY_GB_PER_HOUR else ''}"
                  for topic, size in report.heavy]
        lines.append("")
    total = report.bag_gb_per_hour + report.side_gb_per_hour
    lines.append(f"예상: bag {report.bag_gb_per_hour:.0f} GB/h + LAZ·SVO2 약 "
                 f"{report.side_gb_per_hour:.0f} GB/h = 약 {total:.0f} GB/h")
    if report.hours_left is not None:
        lines.append(f"남은 디스크로 약 {report.hours_left:.1f}시간 녹화할 수 있습니다.")
    if report.duplicates or report.laz_and_bag:
        lines.append("")
        lines.append("같은 데이터를 다른 형태로 두 번 저장합니다:")
        lines += [f"  {topic}  =  {original}" for topic, original in report.duplicates]
        lines += [f"  {topic}  (LAZ와 bag 둘 다)" for topic in report.laz_and_bag]
    return lines


def slower_than_measured(bag_counts: Mapping[str, int], measured_hz: Mapping[str, float],
                         duration_s: float) -> list[str]:
    """Topics the bag holds far fewer messages of than their rate measured before Start implies.

    Too many subscribers can make a driver (the ZED camera above all) publish
    slower than it did before Start, and nothing else would say so.
    """
    if duration_s < SLOW_TOPIC_MIN_S:
        return []
    slow = []
    for topic, count in sorted(bag_counts.items()):
        measured = measured_hz.get(topic, 0.0)
        if not count or measured < SLOW_TOPIC_MIN_HZ:
            continue
        recorded = count / duration_s
        if recorded < SLOW_TOPIC_SHARE * measured:
            slow.append(f"{topic} {recorded:.1f}Hz of {measured:.1f}Hz")
    return slow
