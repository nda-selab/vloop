import json
import numpy as np


def load_time_metadata(path):
    with open(path) as file:
        data = json.load(file)
    if data.get('schema_version') != 1:
        raise ValueError('Unsupported reverse timing metadata schema')
    T = data['forward_end_ns']
    start = data['reverse_start_ns']
    C = data['reflection_constant_ns']
    if not all(type(value) is int for value in (T, start, C)):
        raise ValueError('Timing metadata must contain integer nanoseconds')
    if start <= T or C != T + start:
        raise ValueError('Inconsistent reverse timing metadata')
    return data


def restore_original_time(timestamp, metadata):
    """Input and output trajectory timestamps are absolute ROS seconds."""
    # Center on the reverse start to avoid unnecessary epoch-size arithmetic.
    T = metadata['forward_end_ns'] / 1e9
    reverse_start = metadata['reverse_start_ns'] / 1e9
    return T + (reverse_start - np.asarray(timestamp, dtype=np.float64))
