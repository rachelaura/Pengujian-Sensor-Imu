def encode_depth_sample(sequence, sent_monotonic_ns, depth_m):
    """Encode sequence, monotonic timestamp, and depth as CSV-like text."""
    return f'{sequence},{sent_monotonic_ns},{depth_m:.4f}'


def decode_depth_sample(payload):
    """Decode a sample payload into sequence, timestamp, and depth."""
    sequence, sent_monotonic_ns, depth_m = payload.split(',')
    return int(sequence), int(sent_monotonic_ns), float(depth_m)
