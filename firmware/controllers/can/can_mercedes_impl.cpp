#include "pch.h"
#include "can_mercedes.h"
#include "engine.h"

static bool mercedesCanEnabled = false;

void setMercedesCanEnabled(bool enabled) {
    mercedesCanEnabled = enabled;
    if (enabled) {
        initMercedesCan();
    }
}

void updateMercedesCan() {
    if (!mercedesCanEnabled) {
        return;
    }
    
    updateMercedesCanState();
    sendMercedesCanFrames();
}

// Called from main loop
void onMercedesCanTick() {
    // Send at appropriate intervals
    static int counter = 0;
    counter++;
    
    // Send high-frequency frames every 10ms
    if (counter % 1 == 0) { // 10ms @ 100Hz
        updateMercedesCan();
    }
    
    // Send low-frequency frames every 100ms
    if (counter % 10 == 0) {
        // Send diagnostic frames less frequently
    }
    
    if (counter >= 1000) counter = 0;
}