#pragma once
#include <Wire.h>
#include <stdint.h>

struct EnergieWert {
  const char* status = "WARTET";
  bool gueltig = false;
  double volt = 0;
  double ampere = 0;
  double watt = 0;
  double wattstunden = 0;
};

class EnergieMessung {
 public:
  EnergieMessung(TwoWire& bus, uint8_t adresse, double shuntOhm)
      : bus_(bus), adresse_(adresse), shuntOhm_(shuntOhm) {}

  void begin(bool busBereit, uint32_t jetzt) {
    busBereit_ = busBereit;
    letzterVersuch_ = jetzt - 1000;
    if (!busBereit_) wert_.status = "I2C_AUS";
  }

  void tick(uint32_t jetzt) {
    if (!busBereit_ || jetzt - letzterVersuch_ < (initialisiert_ ? 250u : 1000u)) return;
    letzterVersuch_ = jetzt;
    if (!initialisiert_) {
      uint16_t hersteller, chip;
      if (!lesen(0xFE, hersteller) || !lesen(0xFF, chip)) {
        ungueltig("I2C_FEHLER");
        return;
      }
      if (hersteller != 0x5449 || (chip & 0xFFF0) != 0x2260) {
        ungueltig("KEIN_INA226");
        return;
      }
      // 16 Werte mitteln, je 1,1 ms Wandlung, Bus und Shunt kontinuierlich.
      initialisiert_ = schreiben(0x00, 0x4527);
      ungueltig(initialisiert_ ? "WARTET" : "I2C_FEHLER");
      return;
    }

    uint16_t shunt, bus;
    if (!lesen(0x01, shunt) || !lesen(0x02, bus)) {
      initialisiert_ = false;
      ungueltig("I2C_FEHLER");
      return;
    }
    if (shunt == 0x7FFF || shunt == 0x8000 || (bus & 0x8000)) {
      ungueltig("MESSBEREICH");
      return;
    }

    const double volt = bus * 0.00125;
    const double ampere = static_cast<int16_t>(shunt) * 0.0000025 / shuntOhm_;
    const double watt = volt * ampere;
    const uint32_t abstand = jetzt - letzteMessung_;
    // Nur benachbarte gueltige Werte integrieren. Fehlende Zeit bleibt offen.
    if (wert_.gueltig && abstand <= 1000) {
      wert_.wattstunden += (wert_.watt + watt) * 0.5 * abstand / 3600000.0;
    }
    wert_.status = "OK";
    wert_.gueltig = true;
    wert_.volt = volt;
    wert_.ampere = ampere;
    wert_.watt = watt;
    letzteMessung_ = jetzt;
  }

  const EnergieWert& wert() const { return wert_; }

 private:
  TwoWire& bus_;
  const uint8_t adresse_;
  const double shuntOhm_;
  bool busBereit_ = false;
  bool initialisiert_ = false;
  uint32_t letzterVersuch_ = 0;
  uint32_t letzteMessung_ = 0;
  EnergieWert wert_;

  void ungueltig(const char* status) {
    wert_.status = status;
    wert_.gueltig = false;
  }

  bool lesen(uint8_t reg, uint16_t& wert) {
    bus_.beginTransmission(adresse_);
    if (bus_.write(reg) != 1) {
      bus_.endTransmission();
      return false;
    }
    if (bus_.endTransmission(false) != 0 || bus_.requestFrom(adresse_, size_t{2}) != 2) return false;
    const int high = bus_.read();
    const int low = bus_.read();
    if (high < 0 || low < 0) return false;
    wert = static_cast<uint16_t>((high << 8) | low);
    return true;
  }

  bool schreiben(uint8_t reg, uint16_t wert) {
    bus_.beginTransmission(adresse_);
    bool ok = bus_.write(reg) == 1;
    ok = (bus_.write(static_cast<uint8_t>(wert >> 8)) == 1) && ok;
    ok = (bus_.write(static_cast<uint8_t>(wert)) == 1) && ok;
    return bus_.endTransmission() == 0 && ok;
  }
};
