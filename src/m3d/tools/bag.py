# ----- [Step 10] bag.py: read the messages of a recorded bag, in time order -----
"""Shared by real_trial.py and replay.py: the messages of a ros2 bag (mcap or sqlite3) as (t, topic, msg), t in s
of the laptop's receive time (the recording time, not the robot's header stamps)."""
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import rosbag2_py


def read(path, topics=None):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id=''), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types()}
    while r.has_next():
        topic, data, t = r.read_next()
        if topics is None or topic in topics:
            yield t * 1e-9, topic, deserialize_message(data, types[topic])
