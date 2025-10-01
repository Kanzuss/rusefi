#pragma once
#include <cstdint>

// Transmission types
enum class TransmissionType : uint8_t {
    MANUAL = 0,
    AUTOMATIC = 1,
    SEMI_AUTOMATIC = 2,
    DUAL_CLUTCH = 3,
    CVT = 4,
    UNKNOWN = 255
};

// Gear positions (génériques UI/TCU, pas les nibbles Mercedes)
enum class GearPosition : uint8_t {
    PARK = 0,
    REVERSE = 1,
    NEUTRAL = 2,
    DRIVE = 3,
    SPORT = 4,
    MANUAL = 5,
    LOW = 6,
    FIRST = 8,
    SECOND = 9,
    THIRD = 10,
    FOURTH = 11,
    FIFTH = 12,
    SIXTH = 13,
    SEVENTH = 14,
    EIGHTH = 15,
    UNKNOWN = 255
};

// Transmission modes (génériques)
enum class TransmissionMode : uint8_t {
    NORMAL = 0,
    SPORT = 1,
    COMFORT = 2,
    WINTER = 3,
    ECO = 4,
    RACE = 5,
    MANUAL = 6
};

// Transmission errors
enum class TransmissionError : uint8_t {
    NONE = 0,
    OVERHEAT = 1,
    PRESSURE_LOW = 2,
    PRESSURE_HIGH = 3,
    SOLENOID_FAILURE = 4,
    SENSOR_FAILURE = 5,
    COMMUNICATION_ERROR = 6
};


typedef enum {
    MANUAL,
    MERCEDES_722_6
} TransmissionType;

typedef enum {
    CAN1,
    CAN2
} CanBusIndex;

typedef enum {
    CAN_100KBPS,
    CAN_250KBPS,
    CAN_500KBPS,
    CAN_1MBPS
} canbaudrate;


// Utility functions (noms)
const char* getTransmissionTypeName(TransmissionType type);
const char* getGearPositionName(GearPosition gear);
const char* getTransmissionModeName(TransmissionMode mode);
const char* getTransmissionErrorName(TransmissionError error);

// Generic conversions (faibles garanties - préfère les mappings Mercedes ci-dessous)
GearPosition     uint8ToGearPosition(uint8_t value);
TransmissionMode uint8ToTransmissionMode(uint8_t value);

// -----------------------------------------------------------------------------
// Mercedes-specific helpers
// -----------------------------------------------------------------------------
// Mappe un nibble GS_218h (Mercedes) vers un GearPosition générique UI/TCU.
// Convention utilisée (issue de tes sources et usages existants):
//   0 = N, 11 = R, 13 = P, 1..7 = D1..D7, 8 = CVT->D1 (fallback)
GearPosition mercedesNibbleToGearPosition(uint8_t gs218Nibble);

// Retourne vrai si le nibble indique une position non roulante (N/P/R)
bool mercedesNibbleIsNonDriving(uint8_t gs218Nibble);

// Mappe un octet "mode boîte" EWM_230h (ex: 0=Normal, 1=Sport, 2=Manual…)
TransmissionMode mercedesModeFromEwm(uint8_t ewmModeRaw);
