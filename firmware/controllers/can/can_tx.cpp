/**
 * @file can_tx.cpp
 * @brief CAN transmit scheduler (200 Hz) + integration points
 */

#include "pch.h"

#if EFI_CAN_SUPPORT

#include "can.h"             // rusEFI CAN helpers/macros (CI, CanCycle, CAN_TIMEOUT, etc.)
#include "can_hw.h"
#include "can_dash.h"
#include "obd2.h"
#include "can_sensor.h"
#include "can_bench_test.h"
#include "rusefi_wideband.h"

// --- Mercedes integration (runtime helpers; pas de champ engineConfiguration requis)
#include "can_mercedes.h"

extern CanListener* canListeners_head;

// ctor/destructor ---------------------------------------------------------

CanWrite::CanWrite()
    : PeriodicController<512>("CAN TX", PRIO_CAN_TX, CAN_CYCLE_FREQ) {
}

// Certaines cartes peuvent inhiber l'envoi wideband (ex: PDM, etc.)
PUBLIC_API_WEAK bool boardEnableSendWidebandInfo() {
    return true;
}

// cycle counter 200 Hz ----------------------------------------------------

static uint16_t m_cycleCount = 0;

void resetCanWriteCycle() {
    m_cycleCount = 0;
}

// main periodic task ------------------------------------------------------

void CanWrite::PeriodicTask(efitick_t nowNt) {
    UNUSED(nowNt);

    // Cycle "200 Hz" agrégé -> flags 5/10/20/.../1000 ms
    CanCycle cycle(m_cycleCount);

    // Verbose CAN pacing (laisse l'utilisateur définir la période)
    if (engineConfiguration->enableVerboseCanTx) {
        const int canSleepPeriodMs =
            (engine->pauseCANdueToSerial ? 5 : 1) * engineConfiguration->canSleepPeriodMs;

        const uint16_t cycleCountsPeriodMs = m_cycleCount * CAN_CYCLE_PERIOD;

        if (engineConfiguration->canSleepPeriodMs != 0) {
            if ((cycleCountsPeriodMs % canSleepPeriodMs) == 0) {
                void sendCanVerbose();
                sendCanVerbose();
            }
        }
    }

    // Service des listeners TX qui se déclarent sur ce tick
    {
        CanListener* current = canListeners_head;
        current = current->request();
    }

    // Remise à zéro du cycle à période max
    if (cycle.isInterval(CI::_MAX_Cycle)) {
        m_cycleCount = 0;
    }

    // Mise à jour du "dash" interne
    updateDash(cycle);

    // QC / bancs d’essai (mode HW QC & option extended broadcast)
    if (engineConfiguration->enableExtendedCanBroadcast || isHwQcMode()) {
        if (cycle.isInterval(CI::_100ms)) {
            sendQcBenchEventCounters();
            sendQcBenchRawAnalogValues();
        }
        if (cycle.isInterval(CI::_250ms)) {
            sendQcBenchBoardStatus();
            sendQcBenchButtonCounters();
            sendQcBenchAuxDigitalCounters();
        }
    }

#if EFI_WIDEBAND_FIRMWARE_UPDATE
    // Info wideband AEM X-Series via CAN
    if (engineConfiguration->enableAemXSeries
        && cycle.isInterval(CI::_50ms)
        && boardEnableSendWidebandInfo()) {
        sendWidebandInfo();
    }
#endif

    // --- Intégration Mercedes (CORRECTION: ne plus utiliser engineConfiguration->enableMercedesCan)
    if (isMercedesCanEnabled()) {
        // Laisse la logique périodique côté module Mercedes (timing NT)
        mercedesTransmitPeriodic();

        // Alternative si tu veux accrocher au cycle 200 Hz:
        // mercedesTransmitter.onCycle(cycle);
    }

    // Incrément du cycle 200 Hz
    m_cycleCount++;
}

// flags 5..1000 ms (200 Hz -> 5 ms / tick) --------------------------------

CanInterval CanCycle::computeFlags(uint32_t cycleCount) {
    CanInterval cycleMask = CanInterval::_5ms;

    if ((cycleCount % 2)   == 0) cycleMask |= CI::_10ms;
    if ((cycleCount % 4)   == 0) cycleMask |= CI::_20ms;
    if ((cycleCount % 10)  == 0) cycleMask |= CI::_50ms;
    if ((cycleCount % 20)  == 0) cycleMask |= CI::_100ms;
    if ((cycleCount % 40)  == 0) cycleMask |= CI::_200ms;
    if ((cycleCount % 50)  == 0) cycleMask |= CI::_250ms;
    if ((cycleCount % 100) == 0) cycleMask |= CI::_500ms;
    if ((cycleCount % 200) == 0) cycleMask |= CI::_1000ms;

    return cycleMask;
}

#endif // EFI_CAN_SUPPORT
