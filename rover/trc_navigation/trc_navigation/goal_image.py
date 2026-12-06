"""運営が配るゴール付近の画像から、写っているマーカーの ID を読む（ミッションの読み込み時だけ使う）。

マーカーの種類（DICT_7X7_1000）は大会のルールで決まっている。走行中のマーカー検出（trc_perception）とは
別の機能なので、ファイルは共有せずここで読む。
"""

DICTIONARY = 'DICT_7X7_1000'


def ids_in_image(image) -> list:
    """画像（グレーまたはカラーの numpy 配列）に写っているマーカーの ID（小さい順）。"""
    import cv2
    aruco = cv2.aruco
    dictionary = aruco.getPredefinedDictionary(getattr(aruco, DICTIONARY))
    if image.ndim == 3:
        image = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    try:
        detector = aruco.ArucoDetector(dictionary, aruco.DetectorParameters())
        _, ids, _ = detector.detectMarkers(image)
    except AttributeError:                                  # OpenCV 4.6 以前
        _, ids, _ = aruco.detectMarkers(image, dictionary, parameters=aruco.DetectorParameters_create())
    return [] if ids is None else sorted(int(i) for i in ids.flatten())
