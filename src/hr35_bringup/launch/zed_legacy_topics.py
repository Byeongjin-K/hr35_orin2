"""Old (zed-ros2-wrapper <= v5.0) image topic names for the hr35 ZED X nodes.

zed-ros2-wrapper v5.1.0 renamed `<side>/image_rect_color` to `<side>/color/rect/image`.
The wrapper resolves that name through the node's remap rules before it creates the
image_transport publisher, so remapping the base image topic also moves its /compressed
transport, its `<side>/camera_info` and the `enable_pub_plugins` parameter path back to
the old names used by the GUI preview, the docker overlay, the web viewer, the AR overlay
and ros2_bag_gui.
"""
from launch_ros.actions import SetRemap


def legacy_image_topic_remaps(camera_name):
    node = f'/{camera_name}/{camera_name}_node'
    return [SetRemap(src=f'{node}/{side}/color/rect/image', dst=f'{node}/{side}/image_rect_color')
            for side in ('rgb', 'left', 'right')]
