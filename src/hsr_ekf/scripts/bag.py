"""Shared by the bag scripts: reading a rosbag2 recording."""
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
from rosidl_runtime_py.utilities import get_message


def read(path, topics):
    """Messages on the given topics in the order they were recorded: (topic, time in s, message)."""
    reader = SequentialReader()
    reader.open(StorageOptions(uri=path, storage_id=""), ConverterOptions("", ""))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types() if t.name in topics}
    reader.set_filter(StorageFilter(topics=list(topics)))
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        yield topic, 1e-9 * stamp, deserialize_message(data, types[topic])
