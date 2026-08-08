import os
import sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

# Import the module after setting up path
from drone.mission import start_mission as sm

def test_hex_to_hsv_bounds():
    # Test with a known color: pure green in BGR is (0, 255, 0) -> HSV (60, 255, 255)
    # With tolerance 0, we expect low=high=(60,255,255)
    low, high = sm._hex_to_hsv_bounds("#00FF00", h_tol=0, s_tol=0, v_tol=0)
    assert np.array_equal(low, np.array([60, 255, 255], dtype=np.uint8))
    assert np.array_equal(high, np.array([60, 255, 255], dtype=np.uint8))

    # Test with red: BGR (0,0,255) -> HSV (0,255,255) but note OpenCV H range 0-179, red is 0.
    low, high = sm._hex_to_hsv_bounds("#FF0000", h_tol=0, s_tol=0, v_tol=0)
    assert np.array_equal(low, np.array([0, 255, 255], dtype=np.uint8))
    assert np.array_equal(high, np.array([0, 255, 255], dtype=np.uint8))

if __name__ == '__main__':
    test_hex_to_hsv_bounds()
    print("All mission function tests passed!")