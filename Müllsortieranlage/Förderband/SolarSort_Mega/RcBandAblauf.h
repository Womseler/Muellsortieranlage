#pragma once
#include <stdint.h>

class RcBandAblauf {
 public:
  static constexpr uint32_t LEBENSZEICHEN_MS = 1800;
  static constexpr uint32_t LICHT_STABIL_MS = 150;
  static constexpr uint32_t FOTO_PAUSE_MS = 400;
  static constexpr uint32_t KI_MAX_MS = 60000;
  static constexpr uint32_t VORSCHUB_MAX_MS = 15000;
  static constexpr uint32_t ABWURF_PAUSE_MS = 350;

  enum Phase { AUS, SUCHEN, FOTO_PAUSE, WARTE_KI, WARTE_FREI, WARTE_NAECHSTES, ABWURF_PAUSE, WARTE_WAGEN };
  enum Ereignis { KEINS, SCAN, BELADEN, STOP_KONTAKT, STOP_PC, STOP_KI, STOP_VORSCHUB, STOP_WEG, STOP_OBJEKT };

  void start(uint32_t jetzt, bool frei) {
    nummer_ = 0;
    seitPuls_ = jetzt;
    if (frei) wechsle(SUCHEN, jetzt);
    else fotoPause(jetzt);
  }

  void stopp() { phase_ = AUS; }
  void puls(uint32_t jetzt) { seitPuls_ = jetzt; }
  bool aktiv() const { return phase_ != AUS; }
  bool laeuft() const { return phase_ == SUCHEN || phase_ == WARTE_FREI || phase_ == WARTE_NAECHSTES; }
  uint32_t nummer() const { return nummer_; }

  bool vorschub(uint32_t teil, uint32_t jetzt, bool frei, uint32_t position) {
    if (phase_ != WARTE_KI || teil != nummer_ || frei ||
        jetzt - seitPhase_ >= KI_MAX_MS || jetzt - seitPuls_ >= LEBENSZEICHEN_MS) return false;
    seitVorschub_ = jetzt;
    startPosition_ = position;
    wechsle(WARTE_FREI, jetzt);
    return true;
  }

  bool naechstes(uint32_t teil, uint32_t jetzt, bool frei) {
    if (phase_ != WARTE_WAGEN || teil != nummer_ || frei ||
        jetzt - seitPuls_ >= LEBENSZEICHEN_MS) return false;
    fotoPause(jetzt);
    return true;
  }

  Ereignis tick(uint32_t jetzt, bool frei, bool kontaktOffen, uint32_t position, uint32_t minWeg) {
    if (!aktiv()) return KEINS;
    if (kontaktOffen) return fehler(STOP_KONTAKT);
    // Bei stehender Kamera-Aufnahme kann die KI 60 s rechnen. Vor dem
    // anschliessenden Bandstart muss wieder ein frischer Puls vorliegen.
    if (phase_ != WARTE_KI && jetzt - seitPuls_ >= LEBENSZEICHEN_MS) return fehler(STOP_PC);
    if ((phase_ == WARTE_FREI || phase_ == WARTE_NAECHSTES) &&
        jetzt - seitVorschub_ >= VORSCHUB_MAX_MS) return fehler(STOP_VORSCHUB);

    switch (phase_) {
      case SUCHEN:
        if (stabil(!frei, jetzt)) fotoPause(jetzt);
        break;
      case FOTO_PAUSE:
        if (frei) return fehler(STOP_OBJEKT);
        if (jetzt - seitPhase_ >= FOTO_PAUSE_MS) {
          wechsle(WARTE_KI, jetzt);
          return SCAN;
        }
        break;
      case WARTE_KI:
        if (frei) return fehler(STOP_OBJEKT);
        if (jetzt - seitPhase_ >= KI_MAX_MS) return fehler(STOP_KI);
        break;
      case WARTE_FREI:
        if (stabil(frei, jetzt)) wechsle(WARTE_NAECHSTES, jetzt);
        break;
      case WARTE_NAECHSTES:
        if (stabil(!frei, jetzt)) {
          if (position - startPosition_ < minWeg) return fehler(STOP_WEG);
          wechsle(ABWURF_PAUSE, jetzt);
        }
        break;
      case ABWURF_PAUSE:
        if (frei) return fehler(STOP_OBJEKT);
        if (jetzt - seitPhase_ >= ABWURF_PAUSE_MS) {
          wechsle(WARTE_WAGEN, jetzt);
          return BELADEN;
        }
        break;
      case WARTE_WAGEN:
        if (frei) return fehler(STOP_OBJEKT);
        break;
      default: break;
    }
    return KEINS;
  }

 private:
  Phase phase_ = AUS;
  uint32_t nummer_ = 0, seitPuls_ = 0, seitPhase_ = 0, seitFlanke_ = 0;
  uint32_t seitVorschub_ = 0, startPosition_ = 0;
  bool flanke_ = false;

  bool stabil(bool bedingung, uint32_t jetzt) {
    if (!bedingung) { flanke_ = false; return false; }
    if (!flanke_) { flanke_ = true; seitFlanke_ = jetzt; }
    return jetzt - seitFlanke_ >= LICHT_STABIL_MS;
  }
  void wechsle(Phase phase, uint32_t jetzt) {
    phase_ = phase;
    seitPhase_ = jetzt;
    flanke_ = false;
  }
  void fotoPause(uint32_t jetzt) {
    ++nummer_;
    wechsle(FOTO_PAUSE, jetzt);
  }
  Ereignis fehler(Ereignis grund) {
    stopp();
    return grund;
  }
};
