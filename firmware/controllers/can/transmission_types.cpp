// transmission_types.cpp
// transmission_types.cpp (AJOUTER sous ton getTransmissionTypeName)
#include "transmission_types.h"

bool mercedesNibbleIsNonDriving(uint8_t raw) {
    // Considérons non-roulant: P, N, (option: R pour neutraliser STTR en marche arrière)
    // TODO: Ajuster selon mapping EGS réel
    switch (raw & 0x0F) {
        case 0x0: // inconnu
        case 0xA: // PARK (ex: 0xA)
        case 0xC: // NEUTRAL (ex: 0xC)
        // case 0xB: // REVERSE (décommente si tu veux neutraliser en R)
        case 0xF:
            return true;
        default:
            return false;
    }
}

GearPosition mercedesNibbleToGearPosition(uint8_t raw) {
    switch (raw & 0x0F) {
        case 0x1: return GearPosition::FIRST;
        case 0x2: return GearPosition::SECOND;
        case 0x3: return GearPosition::THIRD;
        case 0x4: return GearPosition::FOURTH;
        case 0x5: return GearPosition::FIFTH;
        case 0x6: return GearPosition::SIXTH;
        case 0x7: return GearPosition::SEVENTH;
        case 0x8: return GearPosition::EIGHTH;
        case 0xB: return GearPosition::REVERSE; // option
        case 0xC: return GearPosition::NEUTRAL;
        case 0xA: return GearPosition::PARK;
        default:  return GearPosition::UNKNOWN;
    }
}
