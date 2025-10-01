#pragma once

// #include "can_tx.h"

#if EFI_CAN_SUPPORT

class MercedesCanTransmitter {
public:
    MercedesCanTransmitter();
    
    void onCycle(const CanCycle& cycle);
    
private:
    void sendEngineData();
    void sendVehicleSpeed();
    void sendGearPosition();
    void sendTorqueData();
    void sendFuelData();
    void sendDiagnosticData();
    void sendSystemStatus();
    
    uint32_t m_cycleCount;
};

void initMercedesCanTransmitter();
MercedesCanTransmitter* getMercedesCanTransmitter();

#endif // EFI_CAN_SUPPORT