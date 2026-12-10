"""USB Mega, mesures a 5 Hz et maintien des consignes a 20 Hz."""
import json
import threading
import time
from collections import deque

import numpy as np
import serial


class Liaison:
    def __init__(self, port, cfg, logfile, execute=False, omega_sign=-1):
        self.cfg, self.execute, self.omega_sign = cfg, execute, omega_sign
        self.usb = serial.Serial(port, 57600, timeout=.01, write_timeout=.2, exclusive=True)
        self.log = open(logfile, 'w')
        self.stop_event = threading.Event()
        self.lock = threading.Lock()
        self.samples = deque(maxlen=100)
        self.latest = None
        self.ready = False
        self.failure = None
        self.armed = False
        self.version = None
        self.geometry_ok = False
        self.last_encoder = 0.
        self.worker = threading.Thread(target=self.run, daemon=True)
        self.worker.start()

    def send(self, command):
        payload = (command + '\n').encode('ascii')
        if self.usb.write(payload) != len(payload):
            raise RuntimeError('Ecriture USB incomplete')
        self.log.write(json.dumps({'t': time.monotonic(), 'tx': command}) + '\n')
        self.log.flush()

    def set_command(self, velocity):
        velocity = np.asarray(velocity, float)
        if velocity.shape != (2,) or not np.isfinite(velocity).all():
            raise ValueError('Consigne invalide')
        if not 0 <= velocity[0] <= self.cfg['v_max_m_s'] + 1e-7 or abs(velocity[1]) > self.cfg['omega_max_rad_s'] + 1e-7:
            raise ValueError('Consigne hors domaine du modele')
        # Seul changement de convention, aucune correction de trajectoire.
        wire = velocity * [1., self.omega_sign]
        with self.lock:
            self.latest = (time.monotonic(), wire)

    def take(self):
        with self.lock:
            rows = list(self.samples)
            self.samples.clear()
        return rows

    def run(self):
        try:
            if self.stop_event.wait(2):
                return
            self.send('STOP')
            self.send('?')
            start = query = time.monotonic()
            poll = sent = 0.
            while not self.stop_event.is_set():
                now = time.monotonic()
                if not self.ready and now - query > .5:
                    self.send('?')
                    query = now
                if not self.ready and now - start > 8:
                    raise RuntimeError('Arduino sans identification attendue')
                if self.ready and now - poll >= .2:
                    self.send('C')
                    poll = now
                if self.execute and self.ready and now - sent >= .05:
                    if self.version != 4 or not self.geometry_ok:
                        raise RuntimeError('Televerser reel/arduino_plateforme/arduino_plateforme.ino (V4, entraxe 0.40 m)')
                    with self.lock:
                        command = self.latest
                    fresh = command is not None and now - command[0] < .35 and now - self.last_encoder < .5
                    if not fresh or np.max(np.abs(command[1])) < 1e-8:
                        if self.armed:
                            self.send('STOP')
                            self.armed = False
                    else:
                        if not self.armed:
                            self.send('ARM')
                            self.armed = True
                        self.send('M%.7f:%.7f' % tuple(command[1]))
                    sent = now
                line = self.usb.readline().decode('ascii', errors='replace').strip()
                if not line:
                    continue
                self.log.write(json.dumps({'t': time.monotonic(), 'rx': line}) + '\n')
                self.log.flush()
                if line.startswith('PLATEFORME_20261208;V='):
                    self.version = int(line.split(';V=')[1].split(';')[0])
                    self.ready = self.version in (3, 4)
                if line.startswith('GEOM:'):
                    actual = np.array(list(map(float, line[5:].split(','))))
                    expected = [self.cfg[k] for k in ('entraxe_m', 'rayon_roue_m', 'encodeur_comptes_tour_g', 'encodeur_comptes_tour_d')] + [self.cfg.get('acceleration_roue_m_s2', .30)]
                    self.geometry_ok = actual.shape == (5,) and np.allclose(actual, expected, atol=1e-5)
                if line.startswith('DEFAUT'):
                    raise RuntimeError(line)
                if line.startswith('ENC:'):
                    dg, dd, ms = map(float, line[4:].split(','))
                    if not np.isfinite([dg, dd, ms]).all() or not 20 <= ms <= 500:
                        continue
                    wheels = np.array([dg, dd]) / [self.cfg['encodeur_comptes_tour_g'], self.cfg['encodeur_comptes_tour_d']] * (2 * np.pi * self.cfg['rayon_roue_m']) / (ms * .001)
                    velocity = np.array([wheels.mean(), self.omega_sign * (wheels[1] - wheels[0]) / self.cfg['entraxe_m']])
                    self.last_encoder = time.monotonic()
                    with self.lock:
                        self.samples.append((self.last_encoder, velocity, wheels, ms * .001))
        except Exception as exc:
            self.failure = str(exc)
        finally:
            try:
                self.send('STOP')
            except Exception:
                pass

    def close(self):
        self.stop_event.set()
        self.worker.join(timeout=3)
        if self.worker.is_alive():
            self.usb.cancel_read()
            self.worker.join(timeout=1)
        self.usb.close()
        self.log.close()
