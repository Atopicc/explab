import sys


def test_cpu():
    import explab
    import explab_framework

    assert explab and explab_framework

    assert not set(sys.modules).intersection(
        {"rclpy", "torch", "warp", "explab_runtime"}
    )
