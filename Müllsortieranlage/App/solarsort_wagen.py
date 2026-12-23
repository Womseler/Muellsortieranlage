"""Isolierte WLAN-Anbindung fuer die vorhandene lokale SolarSort-PC-App."""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import http.client
import json
import math
from pathlib import Path
from secrets import randbelow
import threading
import time
from urllib.error import HTTPError, URLError
from urllib.parse import urlencode, urlsplit
from urllib.request import build_opener, ProxyHandler, HTTPRedirectHandler, Request
from solarsort_gps import GPS_AKTIV, gps_position

KOMPASS_SPEICHERT = "Kalibrierung wird am ESP32 gespeichert."

LEASE_PHASEN = {
    "START_ACK", "GO_ACK", "FAHRT", "KIPP_ACK", "AUSROLLEN", "KIPP_ACK_2",
    "HEBEN", "HALTEN", "SENKEN", "UNTEN_PRUEFEN",
}
SPERR_PHASEN = LEASE_PHASEN | {"AM_ZIEL", "HOME_ACK"}
PHASEN = SPERR_PHASEN | {"HOME_NOETIG", "BEREIT", "FEHLER", "FERTIG"}
V3_SPERR_PHASEN = LEASE_PHASEN | {"BELADE_WARTE", "RUECK_STOPP", "RETURN_ACK", "RUECKFAHRT", "HOME_STOPP"}
V3_PHASEN = V3_SPERR_PHASEN | {"HOME_NOETIG", "BEREIT", "FEHLER", "FERTIG"}
MATERIAL = {1:"Papier / Pappe", 2:"Plastik", 3:"Metall", 4:"Restmuell"}


def antrieb_aktiv(status):
    return status.get("drive_active", status.get("power") == "FAHR") is True


def antrieb_aus(status):
    if "drive_active" in status:
        return status.get("drive_active") is False and status.get("drive_off") is True
    return status.get("drive_off") is True or status.get("power") == "AUS"


def antrieb_text(status):
    if status.get("test_mode") is True:
        return "Pruefmodus"
    if antrieb_aktiv(status):
        return "Freigegeben"
    if "drive_active" in status:
        return "Stopp bestaetigt" if antrieb_aus(status) else "Stopp unbestaetigt"
    return "Aus" if antrieb_aus(status) or status.get("power") == "LADEN" else "--"


def band_basiskennung(status):
    """Der Bandzyklus darf nur in der bestätigten Ladeposition fördern."""
    phase = status.get("phase")
    job, stand = status.get("job"), status.get("load_id")
    stillstand = (antrieb_aus(status) if "drive_active" in status
                  else status.get("power") in ("AUS", "LADEN"))
    if (status.get("profil") == "BOX" and status.get("auto") is True
            and status.get("mode") == "LINIE" and status.get("down") is True
            and stillstand
            and (phase == "BEREIT" or (phase == "FERTIG" and status.get("drive_off") is True))
            and type(job) is int and type(stand) is int and 0 <= stand < 4294967295):
        return job, stand
    return None


@dataclass(frozen=True)
class EnergieWert:
    status: str
    v: float | None = None
    a: float | None = None
    w: float | None = None
    wh: float | None = None

    @classmethod
    def aus_api(cls, daten):
        def zahl(feld):
            wert = daten.get(feld)
            if type(wert) not in (int, float):
                return None
            try:
                wert = float(wert)
            except OverflowError:
                return None
            return wert if math.isfinite(wert) and abs(wert) <= 1e9 else None

        if not isinstance(daten, dict):
            return cls("DATENFEHLER")
        status = daten.get("status")
        wh = zahl("wh")
        if status in ("WARTET", "I2C_AUS", "I2C_FEHLER", "KEIN_INA226", "MESSBEREICH"):
            return cls(status, wh=wh)
        messwerte = [zahl(feld) for feld in ("v", "a", "w")]
        if status != "OK" or any(wert is None for wert in (*messwerte, wh)):
            return cls("DATENFEHLER")
        return cls(status, *messwerte, wh)


@dataclass(frozen=True)
class GpsStand:
    status: dict
    online: bool
    alter: float | None
    spur: tuple
    geladen: tuple | None
    ausstehend: bool
    meldung: str
    fehler: str


class _KeineWeiterleitung(HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        return None


class Wagen:
    """Netzrequests ausserhalb der Kamera-Schleife. Lease nur aus tick() der GUI."""
    def __init__(self, config):
        self._stop = threading.Event()
        self._wakeup = threading.Event()
        self._lock = threading.Lock()
        self._auftraege = deque()
        self._lease = None
        self._box_job = None
        self._letzte_lease = 0.0
        self._last_poll = 0.0
        self._energie_aktiv = False
        self._last_energie = float("-inf")
        self._energie = None
        self._energie_fehler = ""
        self._verlauf = deque(maxlen=125)
        self._gps_sichtbar = False
        self._gps_abfrage = float("-inf")
        self._gps_zeit = None
        self._gps_status = {}
        self._gps_spur = deque(maxlen=240)
        self._gps_route = None
        self._gps_session = None
        self._gps_puls = 0.0
        self._gps_generation = 0
        self._gps_pending = False
        self._gps_meldung = ""
        self._gps_fehler = ""
        self._generation = 0
        self._busy = False
        self._unklar = False
        self._state = {}
        self._state_zeit = 0.0
        self._online = False
        self._fehler = ""
        self._base = ""
        self._key = ""
        self._thread = None
        self.ziel = None
        self.vorschlag = None
        self._opener = build_opener(ProxyHandler({}), _KeineWeiterleitung())
        try:
            cfg = json.loads(Path(config).read_text(encoding="utf-8-sig"))
            dest = urlsplit(cfg["base_url"])
            if (dest.scheme != "http" or not dest.hostname or dest.username or dest.password
                    or dest.path not in ("", "/") or dest.query or dest.fragment):
                raise ValueError("base_url muss eine lokale HTTP-Basisadresse sein")
            if not isinstance(cfg["api_key"], str) or len(cfg["api_key"]) < 16:
                raise ValueError("API-Schluessel mindestens 16 Zeichen")
            self._key = cfg["api_key"]
            self._base = cfg["base_url"].rstrip("/")
        except (ValueError, KeyError, TypeError, OSError) as exc:
            self._fehler = "Wagen-Konfig: " + str(exc)
            return
        self._thread = threading.Thread(target=self._worker, name="SolarSort-Wagen", daemon=True)
        self._thread.start()

    def status(self):
        with self._lock:
            return dict(self._state), self._online, self._fehler

    def band_status(self):
        with self._lock:
            frisch = self._online and not self._unklar and time.monotonic() - self._state_zeit < 1.35
            return dict(self._state), frisch, self._box_job, self._busy

    def band_auftrag(self, box, basis):
        with self._lock:
            if (basis is None or self._busy or self._unklar or not self._online or
                    time.monotonic() - self._state_zeit >= 1.35 or
                    band_basiskennung(self._state) != basis or box not in MATERIAL):
                return False
            self._busy = True
            self._box_job = None
            parameter = {"box": box, "load_id": basis[1] + 1, "beladen": 1}
            self._auftraege.append((self._generation, "auftrag", parameter))
            self._wakeup.set()
            return True

    def energie_anzeigen(self, aktiv):
        with self._lock:
            self._energie_aktiv = aktiv
            self._last_energie = float("-inf")
            if aktiv:
                self._energie = None
                self._energie_fehler = ""
        self._wakeup.set()

    def gps_anzeigen(self, aktiv):
        with self._lock:
            self._gps_sichtbar = aktiv
            if aktiv:
                self._gps_abfrage = float("-inf")
        self._wakeup.set()

    def gps_stand(self):
        with self._lock:
            alter = None if self._gps_zeit is None else time.monotonic() - self._gps_zeit
            online = alter is not None and alter < 2 and not self._gps_fehler
            return GpsStand(dict(self._gps_status), online, alter, tuple(self._gps_spur), self._gps_route,
                            self._gps_pending, self._gps_meldung, self._gps_fehler)

    def gps_spur_leeren(self):
        with self._lock:
            self._gps_spur.clear()

    def gps_aktion(self, op, route="", kalibrierung=None):
        with self._lock:
            if not self._base:
                return "Wagen-Konfiguration fehlt oder ist ungueltig."
            if op == "stop":
                self._gps_generation += 1
                self._gps_session = None
                self._auftraege = deque(a for a in self._auftraege if not a[1].startswith("gps/"))
                parameter = {}
            else:
                if self._gps_pending or self._busy or self._unklar:
                    return "Warte auf die laufende Wagenanfrage."
                if self._gps_zeit is None or self._gps_fehler or time.monotonic() - self._gps_zeit >= 2:
                    return "Wagen-WLAN verbinden und GPS-Status abwarten."
                if self._state.get("auto") or antrieb_aktiv(self._state) or self._gps_status.get("state") in GPS_AKTIV:
                    return "Wagenbetrieb zuerst beenden."
                if op == "route" and 0 < len(route) <= 1024:
                    parameter = {"route_id": randbelow(2**32 - 1) + 1, "wp": route}
                elif op == "start":
                    if self._gps_route != (self._gps_status.get("route_id"), route):
                        return "Aktuelle Route zuerst an den ESP32 senden."
                    if self._gps_status.get("mode") != "GPS" or self._state.get("down") is not True:
                        return "Hebel auf GPS stellen und die Mulde absenken."
                    if self._gps_status.get("fix_ok") is not True:
                        return "Auf einen brauchbaren GPS-Fix warten."
                    parameter = {"route_id": self._gps_route[0], "kind": "preview"}
                elif op == "compass/calibrate" and kalibrierung is not None:
                    if self._gps_status.get("mode") != "STOPP" or not antrieb_aus(self._state):
                        return "Wagen auf STOPP stellen und UNO-Stoppbestaetigung abwarten."
                    if self._gps_status.get("compass_nvs") is not True:
                        return "Kompass-Speicher am ESP32 nicht verfuegbar."
                    parameter = dict(kalibrierung)
                else:
                    return "Geplante Route fehlt."
            self._gps_pending = True
            self._gps_meldung = ""
            version = (self._generation, self._gps_generation)
            auftrag = (version, "gps/" + op, parameter)
            if op == "stop":
                self._auftraege.appendleft(auftrag)
            else:
                self._auftraege.append(auftrag)
            self._wakeup.set()
        return {"route": "Route wird gesendet.", "start": "Vorschau wird gestartet.",
                "stop": "GPS-Stopp wird gesendet.",
                "compass/calibrate": KOMPASS_SPEICHERT}[op]

    def energie_stand(self):
        with self._lock:
            verlauf = tuple(self._verlauf)
            if not self._online:
                return None, self._fehler or "Warte auf den ESP32 im Wagen-WLAN.", verlauf
            if self._state.get("api") != 3:
                return None, "Energiedaten sind mit der ESP32-V6-Firmware verfuegbar.", verlauf
            if self._energie is not None and time.monotonic() - self._last_energie > 3:
                return None, "Warte auf aktuelle Energiedaten.", verlauf
            return self._energie, self._energie_fehler, verlauf

    def blockiert_band(self):
        with self._lock:
            phase = self._state.get("phase")
            if self._state.get("api") == 3:
                auftrag_aktiv = (phase in V3_SPERR_PHASEN or antrieb_aktiv(self._state)
                                 or ("drive_active" in self._state and not antrieb_aus(self._state)))
            else:
                auftrag_aktiv = phase in SPERR_PHASEN
            return self._busy or self._unklar or auftrag_aktiv

    def schlage_vor(self, box):
        self.vorschlag = box if box in MATERIAL else None
        if not self.blockiert_band():
            self.ziel = self.vorschlag

    def naechstes_ziel(self):
        if not self.blockiert_band():
            self.ziel = (self.ziel or 0) % 4 + 1
        return self.ziel

    def tick(self):
        jetzt = time.monotonic()
        with self._lock:
            job = self._state.get("job")
            phase = self._state.get("phase")
            altauftrag = self._state.get("api") == 1 and phase in LEASE_PHASEN
            boxauftrag = (self._state.get("profil") == "BOX" and phase in V3_SPERR_PHASEN
                          and job == self._box_job)
            if (self._online and not self._unklar and (altauftrag or boxauftrag)
                    and job and jetzt-self._letzte_lease >= .26):
                # Nur die juengste Lease vormerken, nie einen Vorrat aufbauen.
                self._lease = (self._generation, job, jetzt)
                self._letzte_lease = jetzt
                self._wakeup.set()

    def aktion(self, op):
        if not self._base:
            return "Wagen-Konfiguration fehlt oder ist ungueltig."
        with self._lock:
            phase = self._state.get("phase")
            if op == "stop":
                self._generation += 1
                self._gps_generation += 1
                self._gps_session = None
                self._gps_pending = False
                self._gps_meldung = "Gesamt-STOPP angefordert."
                self._lease = None
                self._box_job = None
                self._auftraege.clear()
                self._unklar = True
                parameter = {}
            else:
                if not self._online:
                    return "Wagen offline. Mit SolarSort-Wagen WLAN verbinden."
                if self._busy or self._unklar:
                    return "Wagenstatus noch unklar. STOPP senden und Rueckmeldung abwarten."
                if self._state.get("test_mode") is True:
                    return "ESP32 im Pruefmodus: keine Lasten per App schaltbar."
                profil = self._state.get("profil")
                if profil in ("DIREKT", "BOX"):
                    hebel = self._state.get("mode")
                    if op == "home":
                        if hebel != "STOPP":
                            return "Hebel auf STOPP stellen, Wagen an die Basis setzen, dann H."
                        if self._state.get("down") is not True:
                            return "Basis mit abgesenkter Mulde bestaetigen."
                        if "drive_active" in self._state and not antrieb_aus(self._state):
                            return "Basisfreigabe wartet auf die UNO-Stoppbestaetigung."
                        op, parameter = "auto", {"home_ok":1}
                    elif op == "direkt":
                        if hebel != "STOPP":
                            return "Fuer Direktfahrt den Hebel zuerst auf STOPP stellen."
                        if "drive_active" in self._state and not antrieb_aus(self._state):
                            return "Direktfahrt wartet auf die UNO-Stoppbestaetigung."
                        parameter = {}
                    elif op == "start":
                        if profil != "BOX" or phase not in ("BEREIT", "FERTIG") or not self._state.get("auto"):
                            return "Wagen an der Basis aufstellen und Boxautomatik mit H waehlen."
                        if hebel != "LINIE":
                            return "Hebel auf LINIE stellen."
                        if self.ziel not in MATERIAL:
                            return "Gegenstand scannen oder mit J eine Box waehlen."
                        vorher = self._state.get("load_id")
                        if type(vorher) is not int or not 0 <= vorher < 4294967295:
                            return "Uebergabezaehler ungueltig. ESP32-Status pruefen."
                        op, parameter = "auftrag", {"box":self.ziel, "load_id":vorher + 1, "beladen":1}
                    else:
                        return "Die Boxautomatik kippt die Mulde am Boxziel."
                elif self._state.get("line_direct") is True:
                    return "Linienfahrt am Kippschalter starten. K sendet Gesamt-STOPP."
                elif self._state.get("api") == 3:
                    return "V6: Anzeige und Gesamt-STOPP. Fahrtauftraege brauchen die bestaetigte Uebergabe."
                elif op == "home":
                    if phase in LEASE_PHASEN or phase == "HOME_ACK":
                        return "Startposition kann waehrend eines Auftrags nicht bestaetigt werden."
                    parameter = {}
                elif op == "start":
                    if self.ziel not in MATERIAL or phase != "BEREIT":
                        return "Erst Ziel und Startposition bestaetigen."
                    parameter = {"box": self.ziel}
                elif op == "dump":
                    if phase != "AM_ZIEL" or not self._state.get("job"):
                        return "Kippen erst am Haltemarker nach Sichtkontrolle."
                    parameter = {"job": self._state["job"]}
                else:
                    return "Unbekannte Wagenaktion."
            self._busy = True
            self._auftraege.append((self._generation, op, parameter))
            self._wakeup.set()
        return "Wagenbefehl angefordert: " + {
            "home":"Startpunkt", "start":"Abfahrt", "dump":"Kippen", "stop":"STOPP",
            "auto":"Boxautomatik an Basis", "direkt":"Direktfahrt", "auftrag":"Bestaetigte Uebergabe",
        }[op]

    def _antwort(self, op, parameter=None, timeout=.62):
        lesend = op in ("status", "energie", "gps/status")
        data = None if lesend else urlencode(parameter or {}).encode("ascii")
        req = Request(self._base + "/api/" + op, data=data,
                      headers={"X-SolarSort-Key": self._key,
                               "Content-Type": "application/x-www-form-urlencoded"})
        try:
            with self._opener.open(req, timeout=timeout) as response:
                code, raw = response.status, response.read(1501)
        except HTTPError as exc:
            with exc:
                code, raw = exc.code, exc.read(1501)
        if len(raw) > 1500:
            raise ValueError("Antwort zu gross")
        return code, raw

    def _request(self, op, parameter=None):
        code, raw = self._antwort(op, parameter)
        state = json.loads(raw)
        api = state.get("api") if isinstance(state, dict) else None
        phasen = V3_PHASEN if api == 3 else PHASEN
        if (not isinstance(state, dict) or api not in (1, 3)
                or state.get("phase") not in phasen or type(state.get("job")) is not int):
            raise ValueError(str(state.get("error", "Falsche Wagen-Firmware/API")) if isinstance(state,dict)
                             else "Falsche Wagen-Firmware/API")
        return code, state

    def _energie_abrufen(self):
        try:
            code, raw = self._antwort("energie", timeout=.35)
            if code == 404:
                raise ValueError("ESP32-V6-Firmware mit Energie-Endpunkt aufspielen.")
            if code != 200:
                raise ValueError(f"ESP32 meldet HTTP {code} fuer die Energiedaten.")
            daten = json.loads(raw)
            if not isinstance(daten, dict) or not all(k in daten for k in ("solar", "esp32")):
                raise ValueError("Energie-Antwort hat ein unbekanntes Format.")
            werte = (EnergieWert.aus_api(daten["solar"]), EnergieWert.aus_api(daten["esp32"]))
            fehler = ""
        except (OSError, ValueError, URLError, http.client.HTTPException) as exc:
            werte = None
            fehler = "Energiedaten: " + str(exc)
        jetzt = time.monotonic()
        with self._lock:
            self._last_energie = jetzt
            if self._energie_aktiv:
                self._energie = werte
                self._energie_fehler = fehler
                leistungen = (werte[0].w, werte[1].w) if werte else (None, None)
                self._verlauf.append((jetzt, *leistungen))

    def _gps_request(self, version, op, parameter):
        zustand, fehler, code = None, "", 0
        try:
            timeout = .85 if op == "gps/compass/calibrate" else .32 if op in ("gps/status", "gps/lease") else .52
            code, raw = self._antwort(op, parameter, timeout=timeout)
            if code == 404:
                raise ValueError("ESP32-Firmware bietet keinen GPS-Endpunkt.")
            if code == 401:
                raise ValueError("GPS-API-Schluessel stimmt nicht.")
            daten = json.loads(raw)
            if (not isinstance(daten, dict) or daten.get("api") != 1
                    or not isinstance(daten.get("state"), str) or type(daten.get("route_id")) is not int
                    or type(daten.get("session_id")) is not int):
                raise ValueError("Unbekanntes GPS-Antwortformat.")
            zustand = daten
        except (OSError, ValueError, URLError, http.client.HTTPException) as exc:
            fehler = str(exc) or "GPS-Verbindung unterbrochen."
        jetzt = time.monotonic()
        with self._lock:
            if version != (self._generation, self._gps_generation):
                return
            self._gps_abfrage = jetzt
            self._gps_fehler = fehler
            position = None
            if zustand is not None:
                self._gps_zeit = jetzt
                self._gps_status = zustand
                if zustand.get("fix_ok") is True:
                    position = gps_position(zustand.get("position"))
            if (position is not None or self._gps_spur) and (not self._gps_spur or position != self._gps_spur[-1]):
                self._gps_spur.append(position)
            if self._gps_session is not None and (
                    fehler or zustand.get("session_id") != self._gps_session
                    or zustand.get("state") != "VORSCHAU" or code >= 400):
                self._gps_session = None
                self._gps_meldung = "Vorschau beendet: " + (fehler or str(zustand.get("reason", "STOPP")))
            if op in ("gps/status", "gps/lease"):
                return
            self._gps_pending = False
            if fehler or code >= 400:
                grund = fehler or str(zustand.get("error") or zustand.get("reason") or code)
                self._gps_meldung = "GPS-Befehl abgelehnt: " + grund
            elif op == "gps/route" and zustand["route_id"] == parameter["route_id"]:
                self._gps_route = (zustand["route_id"], parameter["wp"])
                self._gps_meldung = "Route auf dem ESP32 bereit."
            elif op == "gps/start" and code == 202 and zustand["state"] == "VORSCHAU" and zustand["session_id"]:
                self._gps_session = zustand["session_id"]
                self._gps_puls = jetzt
                self._gps_meldung = "Vorschau laeuft mit ausgeschaltetem Antrieb."
            elif op == "gps/stop":
                self._gps_meldung = "GPS-Vorschau gestoppt."
            elif (op == "gps/compass/calibrate" and zustand.get("compass_cal_id") == parameter["id"]
                  and zustand.get("compass_calibrated") is True):
                self._gps_meldung = "Kompasskalibrierung dauerhaft gespeichert."
            else:
                self._gps_meldung = "ESP32 hat die GPS-Anfrage nicht bestaetigt."

    def _worker(self):
        while not self._stop.is_set():
            jetzt = time.monotonic()
            with self._lock:
                if self._auftraege:
                    version, op, parameter = self._auftraege.popleft()
                elif self._lease is not None:
                    version, job, zeit = self._lease
                    self._lease = None
                    if jetzt-zeit > .45:
                        continue
                    op, parameter = "lease", {"job":job}
                elif self._gps_session is not None and jetzt - self._gps_puls >= .35:
                    version = self._generation, self._gps_generation
                    op, parameter = "gps/lease", {"session_id": self._gps_session}
                    self._gps_puls = jetzt
                elif jetzt - self._last_poll >= .48:
                    version, op, parameter = self._generation, "status", {}
                elif self._gps_sichtbar and jetzt - self._gps_abfrage >= .55:
                    version = self._generation, self._gps_generation
                    op, parameter = "gps/status", {}
                elif (self._energie_aktiv and self._online and self._state.get("api") == 3
                      and jetzt - self._last_energie >= 1.0):
                    op = "energie"
                else:
                    op = ""
            if not op:
                self._wakeup.wait(.09)
                self._wakeup.clear()
                continue
            if op == "energie":
                self._energie_abrufen()
                continue
            if op.startswith("gps/"):
                self._gps_request(version, op, parameter)
                continue
            try:
                code, state = self._request(op, parameter)
                with self._lock:
                    if version == self._generation:
                        self._state = state
                        self._state_zeit = time.monotonic()
                        self._online = True
                        if op == "auftrag" and code == 202:
                            self._box_job = state["job"]
                        self._fehler = ("Befehl abgelehnt: " + state.get("info","")) if code >= 400 and op not in ("lease", "status") else ""
                        if op not in ("status", "lease"):
                            self._busy = False
                        if not self._busy and state.get("phase") == "FEHLER" and antrieb_aus(state):
                            self._unklar = False
            except (OSError, ValueError, URLError, http.client.HTTPException) as exc:
                with self._lock:
                    if version == self._generation:
                        self._online = False
                        self._fehler = "Wagen nicht erreichbar: " + str(exc)
                        self._lease = None
                        if op not in ("status", "lease"):
                            self._busy = False
                            self._unklar = True
            self._last_poll = time.monotonic()

    def schliessen(self):
        if self._thread is None:
            return
        with self._lock:
            direktfahrt = self._state.get("profil") == "DIREKT" or self._state.get("line_direct") is True
            gps_aktiv = self._gps_session is not None or self._gps_pending
        if not direktfahrt or gps_aktiv:
            self.aktion("stop")
        ende = time.monotonic() + 1.4
        while time.monotonic() < ende:
            with self._lock:
                pending = self._busy
            if not pending:
                break
            time.sleep(.025)
        self._stop.set()
        self._wakeup.set()
