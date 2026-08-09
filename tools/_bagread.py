"""Shared helper: read messages directly out of a rosbag2 recording.

No rclpy.init(), no live subscription, no QoS concern — a bag is bytes on
disk; QoS only governs live pub/sub matching (`ros2 bag play` would need
it, a direct SequentialReader read doesn't). Used by check_twin_occlusion.py
and check_mask_active.py's --bag mode so a static P1/P3 bag replays through
the exact same accumulation logic a live run uses.
"""
import os

import rosbag2_py
import yaml
from rclpy.serialization import deserialize_message


def resolve_storage_id(bag_path, override=None):
    """override wins; else read it from the bag's own metadata.yaml.

    This workspace's `ros2 bag record` defaults to mcap, not sqlite3 —
    StorageOptions(storage_id='') does NOT auto-detect, so guessing a
    default here would silently break on an mcap bag.
    """
    if override:
        return override
    meta_path = os.path.join(bag_path, 'metadata.yaml')
    with open(meta_path) as f:
        meta = yaml.safe_load(f)
    return meta['rosbag2_bagfile_information']['storage_identifier']


def iter_bag_messages(bag_path, topic, msg_type, storage_id=None):
    """Yield deserialized msg_type messages for `topic`, in recorded order.

    Raises ValueError (listing the topics the bag DOES have) if `topic`
    isn't present — a typo'd --topic should fail loud, not silently yield
    zero messages.
    """
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(
            uri=bag_path,
            storage_id=resolve_storage_id(bag_path, storage_id),
        ),
        rosbag2_py.ConverterOptions('', ''),
    )
    names = {t.name for t in reader.get_all_topics_and_types()}
    if topic not in names:
        raise ValueError(f'{topic!r} not in bag {bag_path!r} (has: {sorted(names)})')
    while reader.has_next():
        name, data, _t_ns = reader.read_next()
        if name == topic:
            yield deserialize_message(data, msg_type)
