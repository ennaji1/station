"""Capture finale ArUco reelle, sans ouverture serie ni commande moteur."""
import argparse
import hashlib
import json
import os
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

import cv2
import numpy as np

os.environ['QT_QPA_FONTDIR'] = '/usr/share/fonts/truetype/dejavu'
ROOT = Path(__file__).resolve().parents[1]
from camera_fraiche import CameraFraiche
from observation import Observation


def calculer_cible(samples, observation, size, max_std):
    raw = np.asarray(samples, dtype=float)
    std = raw.std(axis=0)
    if float(std.max()) > max_std:
        raise ValueError('Camera ou robot en mouvement : recommencer avec S')
    canonical = np.array([observation.rectify(corners, size) for corners in raw])
    return dict(coins_bruts_medians=np.median(raw, axis=0).tolist(),
                cible_pixels_rectifies=np.median(canonical, axis=0).tolist(),
                ecart_type_brut_px=std.tolist(), dispersion_max_px=float(std.max()),
                nombre_images=len(raw), taille_image=list(size))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--camera', default='/dev/v4l/by-id/usb-046d_HD_Pro_Webcam_C920-video-index0')
    p.add_argument('--images', type=int, default=30)
    p.add_argument('--dispersion-max', type=float, default=2.)
    a = p.parse_args()
    if a.images < 5 or not np.isfinite(a.dispersion_max) or a.dispersion_max <= 0:
        p.error('Au moins 5 images et dispersion maximale positive')
    cfg_path = ROOT / 'config/geometrie.json'
    cfg = json.loads(cfg_path.read_text())
    observation = Observation(cfg)
    parameters = cv2.aruco.DetectorParameters()
    parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100), parameters)
    cv2.setNumThreads(1)
    camera = CameraFraiche(a.camera)
    window = 'Pose finale | S enregistrer | Q quitter'
    index = 0
    samples = []
    stamps = []
    collecting = False
    message = 'Placer et aligner le robot, puis S'
    try:
        while True:
            frame = camera.read(index)
            if frame is None:
                if cv2.waitKey(1) & 255 in (ord('q'), 27): break
                time.sleep(.005)
                continue
            index, stamp, raw_image = frame
            image = raw_image.copy()
            corners, ids, _ = detector.detectMarkers(raw_image)
            marker = None
            if ids is not None and cfg['aruco_id'] in ids:
                marker = corners[np.flatnonzero(ids.ravel() == cfg['aruco_id'])[0]].reshape(4, 2)
                cv2.aruco.drawDetectedMarkers(image, [marker.reshape(1, 4, 2)], np.array([[cfg['aruco_id']]], np.int32))
                for k, point in enumerate(marker):
                    cv2.putText(image, str(k), tuple(point.astype(int)), cv2.FONT_HERSHEY_SIMPLEX, .8, (0, 255, 255), 2)
            if collecting:
                if marker is None:
                    samples.clear(); stamps.clear()
                    message = 'Marqueur incomplet : attente des quatre coins'
                else:
                    samples.append(marker.copy()); stamps.append(stamp)
                    message = 'Capture stable : %d / %d' % (len(samples), a.images)
                    if len(samples) >= a.images:
                        size = [raw_image.shape[1], raw_image.shape[0]]
                        try:
                            result = calculer_cible(samples, observation, size, a.dispersion_max)
                        except ValueError as exc:
                            message = str(exc); collecting = False
                        else:
                            now = datetime.now(timezone.utc)
                            folder = ROOT / 'donnees/cibles_reelles' / now.strftime('%Y%m%dT%H%M%S_%fZ')
                            folder.mkdir(parents=True)
                            result.update(date_utc=now.isoformat(), source='Capture reelle sans commande moteur',
                                          aruco_id=cfg['aruco_id'], dictionnaire='DICT_4X4_100',
                                          marqueur_cote_m=cfg['marqueur_cote_m'], camera=a.camera,
                                          image_timestamps_monotonic=stamps,
                                          geometrie_reference_sha256=hashlib.sha256(cfg_path.read_bytes()).hexdigest(),
                                          objectif='Pose finale choisie par utilisateur ; orientation du chassis non estimee par cet outil')
                            if not cv2.imwrite(str(folder / 'image_brute.png'), raw_image):
                                raise RuntimeError('Echec enregistrement image brute')
                            (folder / 'geometrie_reference.json').write_text(cfg_path.read_text())
                            (folder / 'cible.json').write_text(json.dumps(result, indent=2) + '\n')
                            print('CIBLE ENREGISTREE :', folder / 'cible.json', flush=True)
                            print('Coins rectifies :', result['cible_pixels_rectifies'], flush=True)
                            print('Dispersion maximale : %.3f px' % result['dispersion_max_px'], flush=True)
                            message = 'ENREGISTRE - Q pour quitter'; collecting = False
            cv2.putText(image, message, (20, 40), cv2.FONT_HERSHEY_SIMPLEX, .8, (0, 255, 0), 2)
            cv2.putText(image, 'S : capturer 30 images | Q : quitter', (20, 80), cv2.FONT_HERSHEY_SIMPLEX, .8, (0, 255, 0), 2)
            cv2.imshow(window, cv2.resize(image, (1280, 720)))
            key = cv2.waitKey(1) & 255
            if key in (ord('q'), 27): break
            if key in (ord('s'), ord('S')):
                collecting = True; samples.clear(); stamps.clear()
            try:
                if cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1: break
            except cv2.error: break
    finally:
        camera.close(); cv2.destroyAllWindows()


if __name__ == '__main__': main()
