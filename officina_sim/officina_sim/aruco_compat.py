"""Wrapper per le API ArUco di OpenCV.

Ubuntu 22.04 (python3-opencv 4.5.4) usa le API "vecchie"
(Dictionary_get, drawMarker, detectMarkers); OpenCV >= 4.7 usa
getPredefinedDictionary / generateImageMarker / ArucoDetector.
Questo modulo nasconde la differenza, così lo stesso codice gira nel
container e su una macchina con OpenCV recente.
"""
import cv2

if not hasattr(cv2, 'aruco'):
    raise ImportError(
        "cv2.aruco non disponibile: serve OpenCV con i moduli contrib "
        "(nel container: sudo apt install python3-opencv)")

_aruco = cv2.aruco


def get_dictionary(name: str):
    """name: es. 'DICT_4X4_50'."""
    dict_id = getattr(_aruco, name)
    if hasattr(_aruco, 'getPredefinedDictionary'):
        return _aruco.getPredefinedDictionary(dict_id)
    return _aruco.Dictionary_get(dict_id)


def draw_marker(dictionary, marker_id: int, side_px: int):
    """Immagine (uint8, 1 canale) del solo marker, bordo nero incluso."""
    if hasattr(_aruco, 'generateImageMarker'):
        return _aruco.generateImageMarker(dictionary, marker_id, side_px)
    return _aruco.drawMarker(dictionary, marker_id, side_px)


def detect(gray, dictionary):
    """Ritorna (corners, ids) come cv2.aruco.detectMarkers."""
    if hasattr(_aruco, 'ArucoDetector'):
        params = _aruco.DetectorParameters()
        detector = _aruco.ArucoDetector(dictionary, params)
        corners, ids, _ = detector.detectMarkers(gray)
    else:
        params = _aruco.DetectorParameters_create()
        corners, ids, _ = _aruco.detectMarkers(gray, dictionary,
                                               parameters=params)
    return corners, ids
