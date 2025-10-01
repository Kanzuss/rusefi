#pragma once

#include "can.h"
#include "engine.h"

class MercedesCanReceiver : public CanListener {
public:
    MercedesCanReceiver();
    
    bool acceptFrame(const size_t busIndex, const CANRxFrame& frame) const override;
    void decodeFrame(const CANRxFrame& frame, efitick_t nowNt) override;

private:
    void processMs210h(const CANRxFrame& frame);
    void processMs212h(const CANRxFrame& frame);
    void processMs308h(const CANRxFrame& frame);
    void processMs608h(const CANRxFrame& frame);
    
    // Helper functions for bit unpacking
    bool unpackBit(const CANRxFrame& frame, uint16_t offset) const;
    uint32_t unpackBits(const CANRxFrame& frame, uint16_t offset, uint8_t length) const;
    uint8_t unpackByte(const CANRxFrame& frame, uint16_t offset) const;
    uint16_t unpackWord(const CANRxFrame& frame, uint16_t offset) const;
};

// Global instance
extern MercedesCanReceiver mercedesCanReceiver;