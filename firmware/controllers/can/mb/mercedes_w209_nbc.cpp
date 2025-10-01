*** /dev/null
--- b/firmware/controllers/can/mb/mercedes_w209_nbc.cpp
@@
+#include "pch.h"
+#include "mercedes_w209_nbc.h"
+#include "engine.h"
+#include "can_hw.h"
+#include "rusefi_config.h"
+
+static uint8_t  s_busIndex     = 0;   // 0 = CAN1, 1 = CAN2
+static uint16_t s_periodMs     = 20;  // défaut si non configuré
+static uint8_t  s_gatewayMode  = 0;   // 0 Off, 1 1->2, 2 2->1, 3 BiDir
+
+namespace mb_w209 {
+    // IDs placeholders (à confirmer pour W209/722.6)
+    constexpr uint32_t ID_ENGINE_STATUS = 0x000; // TODO: renseigner
+    // ... autres IDs moteur/TCU nécessaires
+}
+
+static inline void txOnBus(uint8_t bus, uint32_t id, const uint8_t* data, uint8_t len) {
+    // Adapter à l'API bas-niveau CAN de Proteus F4 (11-bit std)
+    canTransmit(bus, id, 0 /*std id*/, data, len);
+}
+
+static void publishEngineBasics(uint8_t bus) {
+    const uint16_t rpm = (uint16_t) GET_RPM();
+    const uint8_t  tps = (uint8_t) efi::clampI((int)getTPS(), 0, 100);
+    // TODO: couple estimé si requis par le TCU (placeholder)
+
+    uint8_t msg[8] = {0};
+    // TODO: encoder selon format Mercedes (endianness/factors/checks)
+    (void)rpm; (void)tps;
+
+    txOnBus(bus, mb_w209::ID_ENGINE_STATUS, msg, 8);
+}
+
+void mercedesW209NbcInit(const engine_configuration_s* ec) {
+    // Bus NBC
+    s_busIndex    = (ec->nbcBusSelect == 0 /*CAN1*/) ? 0 : 1;
+    s_gatewayMode = ec->nbcGatewayMode;
+    s_periodMs    = (ec->nbcTxPeriodMs > 0) ? ec->nbcTxPeriodMs : 20;
+
+    // TODO: enregistrer les filtres RX pour les IDs TCU une fois connus
+    // ex: canRegisterRx(bus, id, mask, callback)
+}
+
+void mercedesW209NbcPeriodic(void) {
+    // 1) Publier les trames moteur vers le TCU (bus NBC)
+    publishEngineBasics(s_busIndex);
+    // 2) La passerelle (1->2/2->1/BiDir) se gère idéalement en callbacks RX
+}
+
+void mercedesW209NbcOnRx(uint32_t canId, const uint8_t* data, uint8_t dlc, uint8_t busIndex) {
+    // TODO: décoder trames TCU, mettre à jour états, relayer si passerelle active
+    (void)canId; (void)data; (void)dlc; (void)busIndex;
+}
