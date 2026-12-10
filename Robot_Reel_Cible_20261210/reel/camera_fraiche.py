"""Lecture V4L2 continue : seule la derniere image est conservee."""
import threading
import time
import json
from pathlib import Path

import cv2


class CameraFraiche:
    def __init__(self, path, recorder=None):
        self.recorder = recorder
        settings = json.loads((Path(__file__).resolve().parents[1] / 'config/flux_camera.json').read_text())['reel']
        self.cap = cv2.VideoCapture(path, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, settings['largeur'])
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, settings['hauteur'])
        self.cap.set(cv2.CAP_PROP_FPS, settings['fps'])
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)
        self.cap.set(cv2.CAP_PROP_FOCUS, 0)
        if not self.cap.isOpened():
            self.cap.release()
            raise RuntimeError('Camera inaccessible : ' + path)
        if self.recorder is not None:
            self.recorder.event('camera_ouverte', port=path, largeur=self.cap.get(cv2.CAP_PROP_FRAME_WIDTH),
                                hauteur=self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT), fps=self.cap.get(cv2.CAP_PROP_FPS),
                                autofocus=self.cap.get(cv2.CAP_PROP_AUTOFOCUS), focus=self.cap.get(cv2.CAP_PROP_FOCUS))
        self.latest = None
        self.failure = None
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.worker = threading.Thread(target=self.run, daemon=True)
        self.worker.start()

    def run(self):
        index = 0
        try:
            while not self.stop.is_set():
                ok, image = self.cap.read()
                if not ok:
                    raise RuntimeError('Image camera indisponible')
                index += 1
                stamp = time.monotonic()
                if self.recorder is not None:
                    self.recorder.frame(index, stamp, image)
                with self.lock:
                    self.latest = (index, stamp, image)
        except Exception as exc:
            self.failure = str(exc)
        finally:
            self.cap.release()

    def read(self, previous_index):
        if self.failure:
            raise RuntimeError(self.failure)
        with self.lock:
            value = self.latest
        if value is None or value[0] == previous_index:
            return None
        return value[0], value[1], value[2].copy()

    def close(self):
        self.stop.set()
        self.worker.join(timeout=2)
