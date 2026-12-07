// Tipurile de date ale ursului MARTIN.
// Stau într-un fișier separat ca Arduino IDE să le vadă înaintea funcțiilor
// (IDE-ul adaugă singur declarații de funcții la începutul fișierului .ino).
#ifndef TIPURI_MARTIN_H
#define TIPURI_MARTIN_H

#include <stdint.h>

// Un pas dintr-o secvență (înviere / moarte / salut)
struct Step {
  uint16_t ms;     // durata pasului; 0 = durata turului calibrat (R3)
  uint8_t  move;   // Move
  uint8_t  spd;    // viteza
  uint8_t  head;   // H_*
  uint8_t  paws;   // P_*
  uint8_t  jaw;    // J_*
  uint8_t  eyes;   // 0..255
  uint8_t  sound;  // 0 = nimic, altfel nr. melodie
};

// Poziția capului și a labelor la o bătaie de tobă
struct BeatStep { uint8_t head; uint8_t paws; };

// O bucată de sunet făcut de Arduino: frecvența trece de la f0 la f1 în ms;
// chop = sunetul se taie la atâtea ms („rrr")
struct Seg { uint16_t f0, f1, ms; uint8_t chop; };

#endif
