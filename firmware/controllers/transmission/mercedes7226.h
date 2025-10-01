#pragma once

#include <cstdint>
#include "engine.h"
#include "can_hw.h"

// Doit refléter les valeurs de rusefi_config.txt
enum class TransmissionType_e : uint8_t {
    MANUAL = 0,
    MERCEDES_722_6 = 1
};

struct Mercedes7226Config {
    uint8_t  canBusIndex = 0;     // 0: CAN1, 1: CAN2
    uint32_t bitrate    = 500000; // 500 kbps par défaut
    uint16_t periodMs   = 10;     // tick 10 ms
};

class Mercedes7226Can {
public:
    explicit Mercedes7226Can(const Mercedes7226Config& cfg);

    bool init();
    void periodic10ms();
    void onRx(const CANRxFrame& f);

    // Exposition minimale
    uint8_t currentGear() const { return currentGear_; }
    bool    tccLocked()   const { return tccLocked_; }

private:
    // TX: d’après ton can_data_ECM.txt
    void tx_MS_212h(); // RPM + flags EGS (enable/ack)
    void tx_MS_312h(); // couples (static/max/min)
    void tx_MS_210h(); // pédale/états (kickdown/idle/limits)

    // RX: à compléter selon DBC/log EGS -> ECM (PRND/gear/TCC/torque request)
    void handleRx(const CANRxFrame& f);

private:
    Mercedes7226Config cfg_;
    bool ready_ = false;

    // États RX (placeholders en attendant DBC exact)
    uint8_t currentGear_ = 0; // 0=N, 1..5/6 selon EGS
    bool    tccLocked_   = false;
    float   egsTorqueReq_ = 1.0f; // 0..1 (facteur couple demandé)
};
