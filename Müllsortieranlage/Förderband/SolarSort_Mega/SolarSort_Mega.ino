#include <Arduino.h>
#include <AccelStepper.h>
#include <EEPROM.h>
#include <stdio.h>
#include <string.h>
#include "RcBandAblauf.h"

// Mega 2560: Foerderband D26-D29, Lichtschranke A0 und LED D30.
constexpr uint8_t LED_PIN = 30;
constexpr uint8_t LDR_PIN = A0;
constexpr uint8_t SICHERHEIT_PIN = 32;
constexpr bool NC_KONTAKT_VORHANDEN = false;  // Optionaler NC-Kontakt nach GND.
constexpr float BAND_TEMPO = 220.0f;          // Halbschritte pro Sekunde.
constexpr uint32_t RC_ABWURF_MIN_HALBSCHRITTE = 0;
constexpr uint16_t SENSOR_MAGIC = 0x53A5;
constexpr int SENSOR_HYSTERESE = 15;

// Reihenfolge am ULN2003: IN1, IN3, IN2, IN4.
AccelStepper bandMotor(AccelStepper::HALF4WIRE, 26, 28, 27, 29);
RcBandAblauf rcBand;
unsigned long rcSitzung = 0;
bool bandBestromt = false;

struct SensorSpeicher {
  uint16_t magic;
  int16_t grenzwert;
  uint16_t checksum;
};

int16_t lichtGrenzwert = 500;
int sensorRoh = 0;
int referenzFrei = -1, referenzBlockiert = -1;
bool sensorFrei = false;
unsigned long letzteMessung = 0;
char zeilenPuffer[64];
uint8_t zeilenLaenge = 0;
bool zeileVerwerfen = false;

void ladeSchwelle() {
  SensorSpeicher s;
  EEPROM.get(0, s);
  if (s.magic == SENSOR_MAGIC && s.grenzwert > 0 && s.grenzwert < 1023 &&
      s.checksum == (uint16_t)(SENSOR_MAGIC ^ (uint16_t)s.grenzwert)) {
    lichtGrenzwert = s.grenzwert;
  }
}

int leseLdr() {
  long summe = 0;
  for (uint8_t i = 0; i < 8; ++i) summe += analogRead(LDR_PIN);
  return summe / 8;
}

void setzeSchwelle(int16_t wert) {
  lichtGrenzwert = wert;
  const SensorSpeicher s = {SENSOR_MAGIC, wert, (uint16_t)(SENSOR_MAGIC ^ (uint16_t)wert)};
  EEPROM.put(0, s);
  sensorRoh = leseLdr();
  sensorFrei = sensorRoh >= lichtGrenzwert;
  letzteMessung = millis();
}

void aktualisiereSensor() {
  const unsigned long jetzt = millis();
  if (jetzt - letzteMessung < 25) return;
  letzteMessung = jetzt;
  sensorRoh = leseLdr();
  if (sensorRoh >= lichtGrenzwert + SENSOR_HYSTERESE) sensorFrei = true;
  else if (sensorRoh <= lichtGrenzwert - SENSOR_HYSTERESE) sensorFrei = false;
}

bool sicherheitsKontaktOffen() {
  return NC_KONTAKT_VORHANDEN && digitalRead(SICHERHEIT_PIN) == HIGH;
}

void bandAusgangAbgleichen() {
  const bool laeuft = rcBand.laeuft();
  if (laeuft == bandBestromt) return;
  bandBestromt = laeuft;
  if (laeuft) {
    bandMotor.setSpeed(BAND_TEMPO);
    bandMotor.enableOutputs();
  } else {
    bandMotor.disableOutputs();
  }
}

void stoppeBand() {
  rcBand.stopp();
  bandAusgangAbgleichen();
  rcSitzung = 0;
}

void rcMeldung(const __FlashStringHelper* art, bool mitTeil) {
  Serial.print(art);
  Serial.print(' ');
  Serial.print(rcSitzung);
  if (mitTeil) {
    Serial.print(' ');
    Serial.print((unsigned long)rcBand.nummer());
  }
  Serial.println();
}

void rcFehler(unsigned long sitzung, const __FlashStringHelper* grund) {
  Serial.print(F("RC_FEHLER "));
  Serial.print(sitzung);
  Serial.print(' ');
  Serial.println(grund);
}

void brichSitzungAb(const __FlashStringHelper* grund) {
  const unsigned long sitzung = rcSitzung;
  stoppeBand();
  rcFehler(sitzung, grund);
}

void rcBefehl(const char* s) {
  unsigned long id, teil;
  char rest;
  const unsigned long jetzt = millis();
  if (sscanf(s, "RC_START %lu %c", &id, &rest) == 1 && id && id <= 0x7FFFFFFFUL) {
    if (rcBand.aktiv() || sicherheitsKontaktOffen()) {
      rcFehler(id, F("BAND_NICHT_BEREIT"));
      return;
    }
    rcSitzung = id;
    rcBand.start(jetzt, sensorFrei);
    bandAusgangAbgleichen();
    rcMeldung(F("RC_AN"), false);
  } else if (rcBand.aktiv()) {
    if (sscanf(s, "RC_KEEP %lu %c", &id, &rest) == 1 && id == rcSitzung) {
      rcBand.puls(jetzt);
      rcMeldung(F("RC_OK"), false);
    } else if (sscanf(s, "RC_TRANSFER %lu %lu %c", &id, &teil, &rest) == 2 && id == rcSitzung) {
      if (sicherheitsKontaktOffen() || !rcBand.vorschub(teil, jetzt, sensorFrei, bandMotor.currentPosition()))
        brichSitzungAb(F("VORSCHUB_NICHT_FREIGEGEBEN"));
      else
        bandAusgangAbgleichen();
    } else if (sscanf(s, "RC_NEXT %lu %lu %c", &id, &teil, &rest) == 2 && id == rcSitzung) {
      if (sicherheitsKontaktOffen() || !rcBand.naechstes(teil, jetzt, sensorFrei))
        brichSitzungAb(F("NAECHSTES_TEIL_NICHT_AN_LICHTSCHRANKE"));
    }
  }
}

void rcBandTick() {
  using Ablauf = RcBandAblauf;
  const auto ereignis = rcBand.tick(millis(), sensorFrei, sicherheitsKontaktOffen(),
                                    bandMotor.currentPosition(), RC_ABWURF_MIN_HALBSCHRITTE);
  bandAusgangAbgleichen();
  switch (ereignis) {
    case Ablauf::SCAN: rcMeldung(F("RC_SCAN"), true); break;
    case Ablauf::BELADEN: rcMeldung(F("RC_BELADEN"), true); break;
    case Ablauf::STOP_KONTAKT: brichSitzungAb(F("SICHERHEITSKONTAKT")); break;
    case Ablauf::STOP_PC: brichSitzungAb(F("PC_VERBINDUNG")); break;
    case Ablauf::STOP_KI: brichSitzungAb(F("KI_TIMEOUT")); break;
    case Ablauf::STOP_VORSCHUB: brichSitzungAb(F("NAECHSTE_LICHTSCHRANKENFLANKE_FEHLT")); break;
    case Ablauf::STOP_WEG: brichSitzungAb(F("ABSTAND_ZUM_NAECHSTEN_TEIL_ZU_KLEIN")); break;
    case Ablauf::STOP_OBJEKT: brichSitzungAb(F("TEIL_AN_LICHTSCHRANKE_FEHLT")); break;
    default: break;
  }
  if (bandBestromt) bandMotor.runSpeed();
}

void zeigeStatus() {
  Serial.print(F("STATUS steuerung=BAND firmware=V6.0-RC rc="));
  Serial.print(rcSitzung);
  Serial.print(F(" band=")); Serial.print(bandBestromt ? 1 : 0);
  Serial.print(F(" A0=")); Serial.print(sensorRoh);
  Serial.print(F(" schwelle=")); Serial.print(lichtGrenzwert);
  Serial.print(F(" sensorFrei=")); Serial.println(sensorFrei ? 1 : 0);
}

void kalibriereSensor(bool hell) {
  const int wert = leseLdr();
  if (hell) referenzFrei = wert;
  else referenzBlockiert = wert;
  Serial.print(hell ? F("HELL=") : F("DUNKEL="));
  Serial.println(wert);
  if (referenzFrei < 0 || referenzBlockiert < 0) return;
  if (referenzFrei <= referenzBlockiert + 40) {
    Serial.println(F("FEHLER: Sensorwerte zu nah oder umgekehrt"));
    return;
  }
  setzeSchwelle((referenzFrei + referenzBlockiert) / 2);
  Serial.print(F("SENSOR_KALIBRIERT: GRENZWERT="));
  Serial.println(lichtGrenzwert);
}

void verarbeiteBefehl(const char* s) {
  int schwelle;
  char rest;
  if (!*s) return;
  if (strncmp(s, "RC_", 3) == 0) {
    rcBefehl(s);
  } else if (!strcmp(s, "STOP") || !strcmp(s, "BAND_STOP") || !strcmp(s, "AUS")) {
    stoppeBand();
    Serial.println(F("STOP_OK"));
  } else if (!strcmp(s, "STATUS")) {
    zeigeStatus();
  } else if (!strcmp(s, "SENSOR")) {
    Serial.print(F("SENSOR A0=")); Serial.print(sensorRoh);
    Serial.print(F(" GRENZWERT=")); Serial.print(lichtGrenzwert);
    Serial.print(F(" STRAHL=")); Serial.println(sensorFrei ? F("FREI") : F("UNTERBROCHEN"));
  } else if (!strcmp(s, "HILFE")) {
    Serial.println(F("App: B startet den Bandzyklus, K stoppt."));
    Serial.println(F("Konsole: STATUS, SENSOR, STOP, SCHWELLE 500, HELL, DUNKEL."));
  } else if (rcBand.aktiv()) {
    Serial.println(F("FEHLER: Erst STOP, dann Lichtschranke einstellen"));
  } else if (!strcmp(s, "HELL") || !strcmp(s, "DUNKEL")) {
    kalibriereSensor(!strcmp(s, "HELL"));
  } else if (sscanf(s, "SCHWELLE %d %c", &schwelle, &rest) == 1 && schwelle >= 20 && schwelle <= 1000) {
    setzeSchwelle(schwelle);
    zeigeStatus();
  } else {
    Serial.println(F("UNBEKANNTER_BEFEHL (HILFE)"));
  }
}

void leseSerial() {
  uint8_t budget = 128;
  while (Serial.available() && budget--) {
    const char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      zeilenPuffer[zeilenLaenge] = '\0';
      if (!zeileVerwerfen) verarbeiteBefehl(zeilenPuffer);
      zeilenLaenge = 0;
      zeileVerwerfen = false;
    } else if (!zeileVerwerfen) {
      if (zeilenLaenge < sizeof(zeilenPuffer) - 1) zeilenPuffer[zeilenLaenge++] = c;
      else zeileVerwerfen = true;
    }
  }
}

void setup() {
  bandMotor.disableOutputs();
  bandMotor.setMaxSpeed(400);
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);
  pinMode(LDR_PIN, INPUT);
  if (NC_KONTAKT_VORHANDEN) pinMode(SICHERHEIT_PIN, INPUT_PULLUP);
  ladeSchwelle();
  sensorRoh = leseLdr();
  sensorFrei = sensorRoh >= lichtGrenzwert;
  Serial.println(F("READY MEGA2560 SOLARSORT V6.0-RC BAND"));
}

void loop() {
  aktualisiereSensor();
  rcBandTick();
  leseSerial();
}
