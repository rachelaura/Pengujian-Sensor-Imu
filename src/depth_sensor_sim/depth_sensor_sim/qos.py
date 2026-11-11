from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)


def create_depth_qos(reliability):
    """Create the fixed depth topic QoS profile for the requested reliability."""
    policies = {
        'BEST_EFFORT': ReliabilityPolicy.BEST_EFFORT,
        'RELIABLE': ReliabilityPolicy.RELIABLE,
    }
    try:
        reliability_policy = policies[reliability.upper()]
    except (AttributeError, KeyError) as error:
        raise ValueError(
            'reliability must be BEST_EFFORT or RELIABLE'
        ) from error

    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=5,
        reliability=reliability_policy,
        durability=DurabilityPolicy.VOLATILE,
    )
