*** /dev/null
--- b/firmware/controllers/can/mb/mercedes_w209_nbc.h
@@
+#pragma once
+#include "rusefi_types.h"
+
+// Init avec la configuration courante
+void mercedesW209NbcInit(const engine_configuration_s* ec);
+// Tâche périodique : publication des trames moteur / gateway si active
+void mercedesW209NbcPeriodic(void);
+// Callback RX : décodage trames TCU / gateway
+void mercedesW209NbcOnRx(uint32_t canId, const uint8_t* data, uint8_t dlc, uint8_t busIndex);
