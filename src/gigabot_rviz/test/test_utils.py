import pytest
import numpy as np
from sensor_msgs.msg import PointCloud2, PointField


def test_pack_rgb_float():
    """Test RGB packing into float32."""
    from gigabot_rviz._utils import pack_rgb_float
    
    r = np.array([255, 0, 128], dtype=np.uint8)
    g = np.array([0, 255, 64], dtype=np.uint8)
    b = np.array([0, 0, 255], dtype=np.uint8)
    
    result = pack_rgb_float(r, g, b)
    
    assert len(result) == 3
    # Red (255, 0, 0) packed as 0xFF0000 -> float32
    expected_red = np.float32(0xFF0000)
    assert result[0] == expected_red


def test_build_pointcloud2_xyz():
    """Test PointCloud2 builder with XYZ only."""
    from gigabot_rviz._utils import build_pointcloud2_xyz
    
    xyz = np.array([[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]], dtype=np.float32)
    stamp = None  # Will use default
    frame_id = 'base_link'
    
    msg = build_pointcloud2_xyz(xyz, stamp, frame_id)
    
    assert msg.width == 2
    assert msg.height == 1
    assert len(msg.fields) == 3
    assert msg.fields[0].name == 'x'
    assert msg.fields[1].name == 'y'
    assert msg.fields[2].name == 'z'


def test_build_pointcloud2_xyzrgb():
    """Test PointCloud2 builder with XYZ + RGB."""
    from gigabot_rviz._utils import build_pointcloud2_xyzrgb
    
    xyz = np.array([[1.0, 2.0, 3.0]], dtype=np.float32)
    rgb = np.array([[255, 0, 0]], dtype=np.uint8)
    stamp = None
    frame_id = 'base_link'
    
    msg = build_pointcloud2_xyzrgb(xyz, rgb, stamp, frame_id)
    
    assert msg.width == 1
    assert len(msg.fields) == 4
    assert msg.fields[3].name == 'rgb'
    assert msg.point_step == 16


def test_depth_to_colormap():
    """Test depth to colormap conversion."""
    from gigabot_rviz._utils import depth_to_colormap
    
    depth = np.array([[1.0, 2.0, 4.0], [8.0, 8.0, 8.0]], dtype=np.float32)
    valid = np.array([[True, True, True], [False, False, False]])
    max_depth = 8.0
    
    result = depth_to_colormap(depth, valid, max_depth)
    
    assert result.shape == (2, 3, 3)
    assert result.dtype == np.uint8


def test_build_hot_lut():
    """Test Hot LUT shape."""
    from gigabot_rviz._utils import build_hot_lut
    
    lut = build_hot_lut()
    
    assert lut.shape == (256, 3)
    assert lut.dtype == np.uint8
    # First entry should be black (no red)
    assert lut[0, 0] == 0  # B
    assert lut[0, 1] == 0  # G
    assert lut[0, 2] == 0  # R


def test_read_cloud_xyz():
    """Test PointCloud2 reading (with mocked ROS message)."""
    from gigabot_rviz._utils import read_cloud_xyz
    
    # Create minimal PointCloud2 with x, y, z fields
    msg = PointCloud2()
    msg.header.frame_id = 'test'
    msg.height = 1
    msg.width = 3
    msg.fields = [
        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    msg.point_step = 12
    msg.row_step = 36
    msg.is_dense = True
    
    # Create test data: 3 points
    pts = np.array([1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0], dtype=np.float32)
    msg.data = pts.tobytes()
    
    result = read_cloud_xyz(msg)
    
    assert result.shape == (3, 3)
    np.testing.assert_array_almost_equal(result[0], [1.0, 2.0, 3.0])


if __name__ == '__main__':
    pytest.main([__file__, '-v'])
