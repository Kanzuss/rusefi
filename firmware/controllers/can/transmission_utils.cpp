#include "pch.h"
#include "transmission_types.h"

// ==================== Noms (inchangé si tu as déjà) ====================
const char* getTransmissionTypeName(TransmissionType type) {
    switch (type) {
    case TransmissionType::MANUAL:         return "Manual";
    case TransmissionType::AUTOMATIC:      return "Automatic";
    case TransmissionType::SEMI_AUTOMATIC: return "Semi-Automatic";
    case TransmissionType::DUAL_CLUTCH:    return "Dual Clutch";
    case TransmissionType::CVT:            return "CVT";
    default:                               return "Unknown";
    }
}
const char* getGearPositionName(GearPosition gear) {
    switch (gear) {
    case GearPosition::PARK:    return "Park";
    case GearPosition::REVERSE: return "Reverse";
    case GearPosition::NEUTRAL: return "Neutral";
    case GearPosition::DRIVE:   return "Drive";
    case GearPosition::SPORT:   return "Sport";
    case GearPosition::MANUAL:  return "Manual";
    case GearPosition::LOW:     return "Low";
    case GearPosition::FIRST:   return "1st";
    case GearPosition::SECOND:  return "2nd";
    case GearPosition::THIRD:   return "3rd";
    case GearPosition::FOURTH:  return "4th";
    case GearPosition::FIFTH:   return "5th";
    case GearPosition::SIXTH:   return "6th";
    case GearPosition::SEVENTH: return "7th";
    case GearPosition::EIGHTH:  return "8th";
    default:                    return "Unknown";
    }
}
const char* getTransmissionModeName(TransmissionMode mode) {
    switch (mode) {
    case TransmissionMode::NORMAL:  return "Normal";
    case TransmissionMode::SPORT:   return "Sport";
    case TransmissionMode::COMFORT: return "Comfort";
    case TransmissionMode::WINTER:  return "Winter";
    case TransmissionMode::ECO:     return "Eco";
    case TransmissionMode::RACE:    return "Race";
    case TransmissionMode::MANUAL:  return "Manual";
    default:                        return "Unknown";
    }
}
const char* getTransmissionErrorName(TransmissionError error) {
    switch (error) {
    case TransmissionError::NONE:               return "None";
    case TransmissionError::OVERHEAT:           return "Overheat";
    case TransmissionError::PRESSURE_LOW:       return "Pressure Low";
    case TransmissionError::PRESSURE_HIGH:      return "Pressure High";
    case TransmissionError::SOLENOID_FAILURE:   return "Solenoid Failure";
    case TransmissionError::SENSOR_FAILURE:     return "Sensor Failure";
    case TransmissionError::COMMUNICATION_ERROR:return "Communication Error";
    default:                                    return "Unknown Error";
    }
}

// ==================== Conversions génériques (optionnel) ====================
GearPosition uint8ToGearPosition(uint8_t value) {
    // Fallback best-effort pour interfaces non Mercedes.
    if (value >= static_cast<uint8_t>(GearPosition::FIRST) &&
        value <= static_cast<uint8_t>(GearPosition::EIGHTH)) {
        return static_cast<GearPosition>(value);
    }
    switch (value) {
    case static_cast<uint8_t>(GearPosition::PARK):
    case static_cast<uint8_t>(GearPosition::REVERSE):
    case static_cast<uint8_t>(GearPosition::NEUTRAL):
    case static_cast<uint8_t>(GearPosition::DRIVE):
    case static_cast<uint8_t>(GearPosition::SPORT):
    case static_cast<uint8_t>(GearPosition::MANUAL):
    case static_cast<uint8_t>(GearPosition::LOW):
        return static_cast<GearPosition>(value);
    default:
        return GearPosition::UNKNOWN;
    }
}
TransmissionMode uint8ToTransmissionMode(uint8_t value) {
    if (value <= static_cast<uint8_t>(TransmissionMode::MANUAL)) {
        return static_cast<TransmissionMode>(value);
    }
    return TransmissionMode::NORMAL;
}

// ==================== Mercedes-specific helpers ====================
// NB: mapping basé sur les trames GS_218h du fichier de spécification texte.
// 0=N, 1..7=D1..D7, 8=D_CVT, 9=R_CVT, 10=R3, 11=R, 12=R2, 13=P, 14=KRAFTFREI/ABBRUCH, 15=SNV.
// Objectif: projeter ces codes "nibbles" sur nos enums génériques (UI/TCU).

// Détecte toutes les variantes "marche arrière" publiées par GS
static inline bool isReverseNibble(uint8_t raw) {
    // 11=R, 9=R_CVT, 10=R3, 12=R2
    return raw == 11 || raw == 9 || raw == 10 || raw == 12;
}

GearPosition mercedesNibbleToGearPosition(uint8_t gs218Nibble) {
    switch (gs218Nibble) {
    case 0:  return GearPosition::NEUTRAL; // G_N
    case 1:  return GearPosition::FIRST;   // D1
    case 2:  return GearPosition::SECOND;  // D2
    case 3:  return GearPosition::THIRD;   // D3
    case 4:  return GearPosition::FOURTH;  // D4
    case 5:  return GearPosition::FIFTH;   // D5
    case 6:  return GearPosition::SIXTH;   // D6
    case 7:  return GearPosition::SEVENTH; // D7
    case 8:  return GearPosition::FIRST;   // D_CVT -> fallback 1ère
    case 13: return GearPosition::PARK;    // P
    default:
        if (isReverseNibble(gs218Nibble)) {
            return GearPosition::REVERSE;  // R / R2 / R3 / R_CVT
        }
        // 14=KRAFTFREI / ABBRUCH (non roulant), 15=SNV (pas dispo)
        return GearPosition::UNKNOWN;
    }
}

bool mercedesNibbleIsNonDriving(uint8_t gs218Nibble) {
    // Non roulant: N, P, toutes variantes de marche AR, KRAFTFREI/ABBRUCH, SNV
    if (gs218Nibble == 0)  return true;        // N
    if (gs218Nibble == 13) return true;        // P
    if (gs218Nibble == 14) return true;        // Kraftfrei / Abbruch
    if (gs218Nibble == 15) return true;        // SNV
    return isReverseNibble(gs218Nibble);       // R, R2, R3, R_CVT
}

TransmissionMode mercedesModeFromEwm(uint8_t ewmModeRaw) {
    // Mapping simple & robuste (ajuste si ta série/boîte a un codage différent)
    switch (ewmModeRaw) {
    case 0:  return TransmissionMode::NORMAL;
    case 1:  return TransmissionMode::SPORT;
    case 2:  return TransmissionMode::MANUAL;
    case 3:  return TransmissionMode::WINTER;  // fréquemment observé
    // On pourrait mapper d'autres variantes si tu confirmes (ECO/COMFORT/RACE)
    default: return TransmissionMode::NORMAL;
    }
}
