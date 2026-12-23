#pragma once
// WLAN-Passwort nur fuer die WLAN-Verbindung; der API-Schluessel ist davon getrennt.
// Das WLAN-Passwort soll 8..63 Zeichen, der API-Schluessel >= 16 Zeichen haben.
// Beispielwerte bitte lokal vor dem Hardwaretest aendern.
static const char WLAN_NAME[] = "SolarSort-Wagen";
static const char WLAN_PASS[] = "gutenotebitte:)";
static const char API_KEY[] = "SolarSort-lokal-Wechseln-42";

// Zeiten sind Startwerte. Zeit ist kein Nachweis fuer Beladung oder Entleerung.
static const unsigned long BELADE_WARTE_MS = 3000;
static const unsigned long KIPP_HALTE_MS = 2000;

// GPS: Lieferung ohne Motorfreigabe. 1 erlaubt gezielte GPS-Motorprobe
// und, erst mit kalibriertem Kompass, physische Wegpunktfahrt.
// Die Linien-Profil-Einstellung bleibt davon unabhaengig.
#ifndef SOLARSORT_GPS_MOTOR
#define SOLARSORT_GPS_MOTOR 0
#endif
#ifndef SOLARSORT_GPS_KOMPASS
#define SOLARSORT_GPS_KOMPASS 1  // QMC5883P-Rohdaten fuer die GPS-Seite.
#endif
// Erst nach Montage/Kalibrierung setzen. Gilt nur fuer bestaetigten QMC5883P.
#ifndef SOLARSORT_GPS_KALIBRIERT
#define SOLARSORT_GPS_KALIBRIERT 0
#endif
constexpr int KOMPASS_SDA=21, KOMPASS_SCL=22;
constexpr double KOMPASS_X0=0, KOMPASS_Y0=0;
constexpr double KOMPASS_XSKALA=1, KOMPASS_YSKALA=1;
constexpr int KOMPASS_DREHSINN=1; // +1 oder -1, am Wagen verifizieren
constexpr double KOMPASS_NORDKORREKTUR=0; // Montagewinkel plus lokale Missweisung

// Verdrahtungsplan: Endschalter schliesst in Ruhelage GPIO27 gegen 3V3.
// Falls COM am realen Schalter an GND liegt, auf false setzen.
constexpr bool ENDESCHALTER_NACH_3V3 = true;

// INA 1 teilt sich Wire (GPIO21/22) mit dem Kompass.
// INA 2 nutzt Wire1, Pins wie im Schaltplan fuer das 38-polige DevKitC.
constexpr int INA_ESP32_SDA = 19, INA_ESP32_SCL = 23;
constexpr uint8_t INA_SOLAR_ADRESSE = 0x40, INA_ESP32_ADRESSE = 0x40;
// R100 = 0,100 Ohm, R010 = 0,010 Ohm. Je Modul am Aufdruck pruefen.
constexpr double INA_SOLAR_SHUNT_OHM = 0.100;
constexpr double INA_ESP32_SHUNT_OHM = 0.100;
static_assert(INA_SOLAR_SHUNT_OHM > 0 && INA_ESP32_SHUNT_OHM > 0,
              "Der Messwiderstand muss groesser als null sein.");
