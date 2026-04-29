"""Pytest configuration and fixtures for gigabot_rviz tests."""

import pytest


@pytest.fixture
def sample_pointcloud2():
    """Create a sample PointCloud2 message for testing."""
    from sensor_msgs.msg import PointCloud2, PointField
    import numpy as np
    
    msg = PointCloud2()
    msg.header.frame_id = 'test'
    msg.height = 1
    msg.width = 10
    msg.fields = [
        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name='rgb', offset=12, datatype=PointField.FLOAT32, count=1),
    ]
    msg.point_step = 16
    msg.row_step = 160
    msg.is_dense = True
    
    # Generate 10 random points
    xyz = np.random.randn(10, 3).astype(np.float32)
    rgb = np.random.randint(0, 255, (10, 3), dtype=np.uint8)
    
    # Pack RGB
    r = rgb[:, 0].astype(np.uint32)
    g = rgb[:, 1].astype(np.uint32)
    b = rgb[:, 2].astype(np.uint32)
    rgb_packed = (r << 16) | (g << 8) | b
    rgb_float = rgb_packed.view(np.float32)
    
    # Combine into structured array
    pts = np.empty(10, dtype=[
        ('x', np.float32),
        ('y', np.float32),
        ('z', np.float32),
        ('rgb', np.float32),
    ])
    pts['x'] = xyz[:, 0]
    pts['y'] = xyz[:, 1]
    pts['z'] = xyz[:, 2]
    pts['rgb'] = rgb_float
    
    msg.data = pts.tobytes()
    
    return msg


@pytest.fixture
def sample_laserscan():
    """Create a sample LaserScan message for testing."""
    from sensor_msgs.msg import LaserScan
    import numpy as np
    
    msg = LaserScan()
    msg.header.frame_id = 'base_link'
    msg.angle_min = -3.14159
    msg.angle_max = 3.14159
    msg.angle_increment = 0.01745  # ~1 degree
    msg.time_increment = 0.0
    msg.scan_time = 0.1
    msg.range_min = 0.1
    msg.range_max = 30.0
    
    n = int((msg.angle_max - msg.angle_min) / msg.angle_increment)
    msg.ranges = [5.0] * n
    msg.ranges[0] = 1.0  # One obstacle at front
    msg.ranges[n//2] = 2.0  # One at right
    msg.intensities = []
    
    return msg


@pytest.fixture
def mock_rclpy(monkeypatch):
    """Mock rclpy for testing without ROS runtime."""
    class MockNode:
        def __init__(self, name):
            self.name = name
            
        def get_logger(self):
            return MockLogger()
            
    class MockLogger:
        def info(self, msg):
            pass
        def warn(self, msg):
            pass
        def error(self, msg):
            pass
        def debug(self, msg):
            pass
            
    class MockTime:
        def nanoseconds(self):
            return 0
            
    class MockClock:
        def now(self):
            return MockTime()
            
    class MockQoS:
        pass
        
    mock = pytest.MagicMock()
    mock.Node = MockNode
    mock.time.Time = MockTime
    mock.duration.Duration = MockTime
    mock.qos.QoSProfile = MockQoS
    
    monkeypatch.setitem({'rclpy': mock}, 'Node', MockNode)
