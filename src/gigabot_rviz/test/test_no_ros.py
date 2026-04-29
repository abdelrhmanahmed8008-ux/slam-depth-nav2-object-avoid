#!/usr/bin/env python3
"""Simple unit tests that don't require ROS 2 dependencies."""

import sys
import os

# Add the gigabot_rviz package to path
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'gigabot_rviz'))

import numpy as np


def test_pack_rgb_float():
    """Test RGB packing into float32."""
    from _utils import pack_rgb_float
    
    r = np.array([255, 0, 128], dtype=np.uint8)
    g = np.array([0, 255, 64], dtype=np.uint8)
    b = np.array([0, 0, 255], dtype=np.uint8)
    
    result = pack_rgb_float(r, g, b)
    
    assert len(result) == 3
    expected_red = np.float32(0xFF0000)
    assert result[0] == expected_red
    print("✓ test_pack_rgb_float passed")


def test_build_hot_lut():
    """Test Hot LUT shape."""
    from _utils import build_hot_lut
    
    lut = build_hot_lut()
    
    assert lut.shape == (256, 3)
    assert lut.dtype == np.uint8
    assert lut[0, 0] == 0
    assert lut[0, 1] == 0
    assert lut[0, 2] == 0
    print("✓ test_build_hot_lut passed")


def test_depth_to_colormap():
    """Test depth to colormap conversion."""
    from _utils import depth_to_colormap
    
    depth = np.array([[1.0, 2.0, 4.0], [8.0, 8.0, 8.0]], dtype=np.float32)
    valid = np.array([[True, True, True], [False, False, False]])
    max_depth = 8.0
    
    result = depth_to_colormap(depth, valid, max_depth)
    
    assert result.shape == (2, 3, 3)
    assert result.dtype == np.uint8
    print("✓ test_depth_to_colormap passed")


def test_depth_to_colormap_with_danger_zone():
    """Test depth to colormap with danger zone."""
    from _utils import depth_to_colormap
    
    depth = np.array([[0.5, 1.0, 4.0]], dtype=np.float32)
    valid = np.array([[True, True, True]])
    max_depth = 8.0
    danger_zone = 0.8
    
    result = depth_to_colormap(depth, valid, max_depth, danger_zone)
    
    assert result.shape == (1, 3, 3)
    # First pixel should be in danger zone, brightened
    assert result[0, 0, 2] == 255  # Red channel should be maxed
    print("✓ test_depth_to_colormap_with_danger_zone passed")


def test_voxel_downsample():
    """Test voxel downsampling logic."""
    # This is inline since _utils doesn't have it yet
    xyz = np.array([[0.0, 0.0, 0.0], [0.01, 0.01, 0.01], [10.0, 10.0, 10.0]], dtype=np.float32)
    rgb = np.array([[255, 0, 0], [0, 255, 0], [0, 0, 255]], dtype=np.uint8)
    voxel_size = 0.02
    
    coords = np.round(xyz / voxel_size).astype(np.int32)
    _, unique_idx, inverse = np.unique(coords, axis=0, return_index=True, return_inverse=True)
    
    # Should keep first two points (same voxel) and third point (different voxel)
    assert len(unique_idx) == 2
    print("✓ test_voxel_downsample passed")


def test_rgb_packing_edge_cases():
    """Test RGB packing edge cases."""
    from _utils import pack_rgb_float
    
    # White
    r = np.array([255], dtype=np.uint8)
    g = np.array([255], dtype=np.uint8)
    b = np.array([255], dtype=np.uint8)
    result = pack_rgb_float(r, g, b)
    assert result[0] == np.float32(0xFFFFFF)
    
    # Black
    r = np.array([0], dtype=np.uint8)
    g = np.array([0], dtype=np.uint8)
    b = np.array([0], dtype=np.uint8)
    result = pack_rgb_float(r, g, b)
    assert result[0] == np.float32(0x0)
    
    print("✓ test_rgb_packing_edge_cases passed")


if __name__ == '__main__':
    test_pack_rgb_float()
    test_build_hot_lut()
    test_depth_to_colormap()
    test_depth_to_colormap_with_danger_zone()
    test_voxel_downsample()
    test_rgb_packing_edge_cases()
    
    print("\n✓ All tests passed!")
