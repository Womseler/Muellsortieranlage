"""Liest die Foerderbandkamera im Hintergrund fuer Vorschau und Scans."""

import os
from threading import Condition, Thread
import time

import cv2


class Kamera:
    def __init__(self, index):
        self._zustand = Condition()
        self._index = index
        self._generation = 0
        self._geschlossen = False
        self._bild = None
        self._bildzeit = 0.0
        self._bildnummer = 0
        self._fps = 0
        self._meldung = f"Kamera {index} wird verbunden"
        self._backends = (("DirectShow", cv2.CAP_DSHOW), ("Media Foundation", cv2.CAP_MSMF)) if os.name == "nt" else (
            ("System", cv2.CAP_ANY),
        )
        self._thread = Thread(target=self._lesen, name="SolarSort-Kamera", daemon=True)
        self._thread.start()

    def neu_verbinden(self, naechste=False):
        with self._zustand:
            if naechste:
                self._index = (self._index + 1) % 5
            self._generation += 1
            self._bild = None
            self._meldung = f"Kamera {self._index} wird verbunden"
            self._zustand.notify_all()
            return self._meldung

    def stand(self):
        with self._zustand:
            if self._bild is not None and time.monotonic() - self._bildzeit >= .6:
                return None, f"{self._meldung}: kein aktuelles Bild", 0
            return self._bild, self._meldung, self._fps if self._bild is not None else 0

    def frisches_scanbild(self):
        with self._zustand:
            if self._bild is None:
                return None
            generation = self._generation
            ziel = self._bildnummer + 3
            # Drei Bilder nach dem Stopp des Bands abwarten, wie beim bisherigen Scan.
            self._zustand.wait_for(
                lambda: self._abgebrochen(generation) or self._bild is None or self._bildnummer >= ziel,
                timeout=.6,
            )
            if not self._abgebrochen(generation) and self._bildnummer >= ziel:
                return self._bild
            return None

    def schliessen(self):
        with self._zustand:
            self._geschlossen = True
            self._bild = None
            self._zustand.notify_all()
        self._thread.join(timeout=.25)

    def _abgebrochen(self, generation):
        return self._geschlossen or self._generation != generation

    def _pause(self, generation, sekunden):
        with self._zustand:
            return self._zustand.wait_for(lambda: self._abgebrochen(generation), timeout=sekunden)

    def _lesen(self):
        while True:
            with self._zustand:
                if self._geschlossen:
                    return
                index, generation = self._index, self._generation
            for name, backend in self._backends:
                with self._zustand:
                    if self._abgebrochen(generation):
                        break
                self._stream(index, generation, name, backend)
            with self._zustand:
                if not self._abgebrochen(generation):
                    versucht = " / ".join(name for name, _ in self._backends)
                    self._meldung = f"Kamera {index}: kein Bild ({versucht})"
            self._pause(generation, 2.0)

    def _stream(self, index, generation, name, backend):
        cap = None
        try:
            cap = cv2.VideoCapture(index, backend)
            if not cap.isOpened():
                return
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
            fehlversuche = 0
            while fehlversuche < 3:
                with self._zustand:
                    if self._abgebrochen(generation):
                        return
                ok, bild = cap.read()
                if not ok or bild is None or bild.size == 0 or bild.ndim != 3 or bild.shape[2] != 3:
                    fehlversuche += 1
                    if self._pause(generation, .05):
                        return
                    continue
                fehlversuche = 0
                with self._zustand:
                    if self._abgebrochen(generation):
                        return
                    jetzt = time.monotonic()
                    self._fps = round(1 / max(jetzt - self._bildzeit, .001)) if self._bild is not None else 0
                    self._bild = bild
                    self._bildzeit = jetzt
                    self._bildnummer += 1
                    self._meldung = f"Kamera {index} / {name}"
                    self._zustand.notify_all()
        except (cv2.error, OSError) as exc:
            print(f"Kamera {index} / {name}: {exc}")
        finally:
            with self._zustand:
                if not self._abgebrochen(generation):
                    self._bild = None
                    self._zustand.notify_all()
            if cap is not None:
                cap.release()
