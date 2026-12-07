import numpy as np
import pytest

from trc_navigation.goal_image import ids_in_image


def _marker_image(mid, px=300, margin=100):
    cv2 = pytest.importorskip('cv2')
    if not hasattr(cv2, 'aruco'):
        pytest.skip('cv2.aruco がない')
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_7X7_1000)
    try:
        m = cv2.aruco.generateImageMarker(d, mid, px)
    except AttributeError:
        m = cv2.aruco.drawMarker(d, mid, px)
    img = np.full((px + 2 * margin, px + 2 * margin), 255, np.uint8)
    img[margin:margin + px, margin:margin + px] = m
    return img


def test_ids_in_image():
    img = _marker_image(123)
    assert ids_in_image(img) == [123]
    assert ids_in_image(np.dstack([img, img, img])) == [123]       # カラーでも
    assert ids_in_image(np.full((200, 200), 255, np.uint8)) == []
