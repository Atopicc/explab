import sys
def test_cpu():
    import explab, explab_framework
    assert not set(sys.modules).intersection({'rclpy','torch','warp','explab_runtime'})
