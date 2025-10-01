#pragma once

#include "pch.h"
#include "can.h"
#include "engine.h"
#include "sensor.h"
#include "can_mercedes_config.h"   // définitions Telemetry/Arbitration/IDs/bits

// --- Helpers communs ---

// ID 11/29 bits selon IDE
inline uint32_t getCanId(const CANRxFrame& rx) {
#if defined(CAN_EID) && defined(CAN_SID)
    return rx.IDE ? CAN_EID(rx) : CAN_SID(rx);
#else
    // Fallback si macros non définies (selon version ChibiOS)
    return rx.IDE ? rx.EID : rx.SID;
#endif
}

// TPS 'DriverThrottleIntent' normalisé 0..1
inline float getDriverTps01() {
    // rusEFI publie DriverThrottleIntent en % (0..100) -> on convertit en 0..1
    return Sensor::getOrZero(SensorType::DriverThrottleIntent) / 100.0f;
}