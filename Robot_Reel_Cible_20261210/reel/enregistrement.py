"""Images brutes avant surimpression ; ecriture asynchrone et pertes comptabilisees."""
import json
import queue
import threading
import time
from pathlib import Path

import cv2


class Enregistrement:
    def __init__(self, folder, capacity=16):
        self.folder = Path(folder)
        (self.folder / 'images').mkdir(parents=True, exist_ok=True)
        self.pending = queue.Queue(maxsize=capacity)
        self.lock = threading.Lock()
        self.events = (self.folder / 'vision.jsonl').open('w', buffering=1)
        self.index = (self.folder / 'images.jsonl').open('w', buffering=1)
        self.stop = threading.Event()
        self.failure = None
        self.accepted = self.saved = self.dropped = 0
        self.worker = threading.Thread(target=self.run, daemon=True)
        self.worker.start()

    def event(self, kind, **values):
        row = dict(type=kind, t=time.monotonic(), **values)
        with self.lock:
            self.events.write(json.dumps(row) + '\n')

    def frame(self, index, stamp, image):
        try:
            self.pending.put_nowait((index, stamp, image.copy()))
            self.accepted += 1
        except queue.Full:
            self.dropped += 1
            self.event('image_non_enregistree', image_index=index, image_t=stamp,
                       raison='file_ecriture_pleine')

    def run(self):
        try:
            while not self.stop.is_set() or not self.pending.empty():
                try:
                    index, stamp, image = self.pending.get(timeout=.1)
                except queue.Empty:
                    continue
                name = 'images/%09d.jpg' % index
                if not cv2.imwrite(str(self.folder / name), image,
                                   [cv2.IMWRITE_JPEG_QUALITY, 95]):
                    raise RuntimeError('Impossible d enregistrer ' + name)
                self.index.write(json.dumps(dict(image_index=index, t=stamp, fichier=name,
                                                taille=[image.shape[1], image.shape[0]])) + '\n')
                self.saved += 1
        except Exception as exc:
            self.failure = str(exc)
            self.event('erreur_enregistrement', erreur=self.failure)

    def close(self):
        self.stop.set()
        self.worker.join()
        self.event('fin_enregistrement', images_acceptees=self.accepted,
                   images_enregistrees=self.saved, images_perdues=self.dropped,
                   erreur=self.failure)
        self.events.close()
        self.index.close()
        (self.folder / 'enregistrement.json').write_text(json.dumps(dict(
            images_acceptees=self.accepted, images_enregistrees=self.saved,
            images_perdues=self.dropped, erreur=self.failure,
            format='JPEG qualite 95, images capturees avant annotation ; timestamps individuels',
        ), indent=2))
