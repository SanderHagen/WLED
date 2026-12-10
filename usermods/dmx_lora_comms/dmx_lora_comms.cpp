#include <Arduino.h>
#include "wled.h"
#ifdef ARDUINO_ARCH_ESP32
  #include <esp_system.h>
  #include <esp_wifi.h>
#endif

// ---------------------------------------------------------------------------
// Set to 0 for a silent production build. At 1 the usermod prints a boot
// report, the AT sequence with timings, and a heartbeat every 5s on UART0
// (115200). All output is rate limited so logging can never starve WLED.
// ---------------------------------------------------------------------------
#ifndef DMXLORA_DEBUG
  #define DMXLORA_DEBUG 0
#endif

// Set to 1 to print the WiFi SSID and passphrase in PLAINTEXT. Off by default:
// the fingerprint below catches the realistic failure modes (truncation, stray
// whitespace, smart quotes) without putting the PSK in a log you might paste.
#ifndef DMXLORA_SHOW_PSK
  #define DMXLORA_SHOW_PSK 0
#endif

#if DMXLORA_DEBUG
  #define DLOG(fmt, ...)  Serial.printf("[LoRa %7lu] " fmt "\n", millis(), ##__VA_ARGS__)
#else
  #define DLOG(fmt, ...)  do {} while (0)
#endif

#define LORA_SERIAL Serial2
#define LORA_RX_PIN 16
#define LORA_TX_PIN 17
#define AUX_PIN     4

const char _name[] PROGMEM = "DmxLoRaComms";

class DmxLoRaComms : public Usermod {
    private:
        int  dmxChannel         = 0;
        int  currentPreset      = -1;
        bool shouldDoLoraSetup  = true;
        uint32_t lastHash       = 0;
        bool serialReady        = false;

        // ---- Non-blocking receive accumulator ------------------------------
        // Never use readString()/readStringUntil(): both block until _timeout ms
        // of COMPLETE silence, which never arrives if the module keeps talking.
        static constexpr size_t RX_BUF_SIZE = 512;
        char     rxBuf[RX_BUF_SIZE];
        uint16_t rxLen = 0;
        static constexpr uint16_t MAX_BYTES_PER_LOOP = 256;

        // ---- Diagnostics counters ------------------------------------------
        uint32_t totalBytes = 0, bytesSinceBeat = 0;
        uint32_t totalLines = 0, jsonErrors = 0, dupFrames = 0;
        uint32_t loopIters  = 0;
        uint32_t maxLoopUs  = 0;
        uint32_t beatTime   = 0;
        uint32_t lastDumpMs = 0;
        bool     everReceived = false;
        bool     wasConnected = false;
        bool     sweepReported = false;
        char     lastSent[16] = {0};   // for loopback (TX-shorted-to-RX) detection

        // ---- Non-blocking AT configuration state machine --------------------
        enum CfgStep : uint8_t {
            CFG_IDLE = 0, CFG_WAIT_BOOT, CFG_DEFAULT, CFG_ENTER_CMD,
            CFG_SF7, CFG_EXIT_CMD, CFG_DONE
        };
        CfgStep  cfgStep      = CFG_IDLE;
        uint32_t cfgStepStart = 0;

        static uint16_t stepDelayMs(CfgStep s) {
            switch (s) {
                case CFG_WAIT_BOOT: return 1500;
                case CFG_DEFAULT:   return 1500;
                case CFG_ENTER_CMD: return 1000;
                case CFG_SF7:       return  500;
                case CFG_EXIT_CMD:  return 1000;
                default:            return    0;
            }
        }

        void sendCmd(const char* cmd) {
            strncpy(lastSent, cmd, sizeof(lastSent) - 1);
            lastSent[sizeof(lastSent) - 1] = '\0';
            LORA_SERIAL.println(cmd);
            DLOG("TX -> \"%s\"  (rx so far: %lu bytes)", cmd, (unsigned long)totalBytes);
        }

        void enterCfgStep(CfgStep s) {
            cfgStep = s; cfgStepStart = millis();
            switch (s) {
                case CFG_DEFAULT:   sendCmd("AT+DEFAULT"); break;
                case CFG_ENTER_CMD: sendCmd("+++");        break;
                case CFG_SF7:       sendCmd("AT+SF7");     break;
                case CFG_EXIT_CMD:  sendCmd("+++");        break;
                case CFG_DONE:
                    DLOG("AT sequence done. %lu bytes received during config.", (unsigned long)totalBytes);
                    if (totalBytes == 0)
                        DLOG("WARNING: module answered NOTHING. Check wiring: ESP32 RX(GPIO%d) <- module TX, ESP32 TX(GPIO%d) -> module RX, and that the module has power.", LORA_RX_PIN, LORA_TX_PIN);
                    cfgStep = CFG_IDLE;
                    break;
                default: break;
            }
        }

        void handleLoraConfig() {
            if (cfgStep == CFG_IDLE) return;
            if (millis() - cfgStepStart < stepDelayMs(cfgStep)) return;
            switch (cfgStep) {
                case CFG_WAIT_BOOT: enterCfgStep(CFG_DEFAULT);   break;
                case CFG_DEFAULT:   enterCfgStep(CFG_ENTER_CMD); break;
                case CFG_ENTER_CMD: enterCfgStep(CFG_SF7);       break;
                case CFG_SF7:       enterCfgStep(CFG_EXIT_CMD);  break;
                case CFG_EXIT_CMD:  enterCfgStep(CFG_DONE);      break;
                default:            cfgStep = CFG_IDLE;          break;
            }
        }

#if DMXLORA_DEBUG
        // Hex + printable dump of unparseable traffic, at most once per 2s.
        void dumpRaw(const char* line, uint16_t len) {
            if (millis() - lastDumpMs < 2000) return;
            lastDumpMs = millis();
            uint16_t n = len > 48 ? 48 : len;
            char hex[48 * 3 + 1]; char asc[48 + 1];
            for (uint16_t i = 0; i < n; i++) {
                snprintf(hex + i * 3, 4, "%02X ", (uint8_t)line[i]);
                asc[i] = (line[i] >= 32 && line[i] < 127) ? line[i] : '.';
            }
            asc[n] = '\0';
            DLOG("RAW (%u of %u bytes): %s| %s", n, len, hex, asc);
            if (lastSent[0] && strstr(line, lastSent))
                DLOG("!! ECHO of \"%s\" seen on RX - TX(GPIO%d) looks SHORTED to RX(GPIO%d)", lastSent, LORA_TX_PIN, LORA_RX_PIN);
        }

        static const char* resetReasonStr() {
        #ifdef ARDUINO_ARCH_ESP32
            switch (esp_reset_reason()) {
                case ESP_RST_POWERON:  return "power-on";
                case ESP_RST_EXT:      return "external pin";
                case ESP_RST_SW:       return "software restart";
                case ESP_RST_PANIC:    return "PANIC / exception";
                case ESP_RST_INT_WDT:  return "interrupt watchdog";
                case ESP_RST_TASK_WDT: return "task watchdog";
                case ESP_RST_WDT:      return "other watchdog";
                case ESP_RST_DEEPSLEEP:return "deep sleep wake";
                case ESP_RST_BROWNOUT: return "*** BROWNOUT (power rail sagged) ***";
                case ESP_RST_SDIO:     return "SDIO";
                default:               return "unknown";
            }
        #else
            return "n/a";
        #endif
        }

        // Byte-level inspection of a stored credential. Invisible damage -
        // a trailing space, a smart quote pasted from a document, a truncated
        // field - is what actually breaks WPA2 auth, and none of it shows up
        // when you just look at the string.
        void inspect(const char* label, const char* v, size_t declaredMax) {
            size_t len = strlen(v);
            bool nonAscii = false, ctrl = false;
            uint32_t sum = 2166136261u;             // FNV-1a, for comparing against a known-good
            for (size_t k = 0; k < len; k++) {
                uint8_t c = (uint8_t)v[k];
                if (c > 126) nonAscii = true;
                if (c < 32)  ctrl = true;
                sum = (sum ^ c) * 16777619u;
            }
            bool lead  = len && (v[0] == ' '  || v[0] == '\t');
            bool trail = len && (v[len-1] == ' ' || v[len-1] == '\t');

            DLOG("  %s: %u chars (field holds %u), fnv1a=%08lX%s%s%s%s",
                 label, (unsigned)len, (unsigned)(declaredMax - 1), (unsigned long)sum,
                 lead     ? "  !!LEADING-WHITESPACE" : "",
                 trail    ? "  !!TRAILING-WHITESPACE" : "",
                 nonAscii ? "  !!NON-ASCII BYTES"    : "",
                 ctrl     ? "  !!CONTROL CHARS"      : "");

            if (len && len == declaredMax - 1)
                DLOG("  %s: !! exactly fills the field - probably TRUNCATED on save", label);

        #if DMXLORA_SHOW_PSK
            DLOG("  %s: plaintext = \"%s\"", label, v);
            char hex[3 * 32 + 1];
            for (size_t off = 0; off < len; off += 32) {
                size_t n = (len - off > 32) ? 32 : len - off;
                for (size_t k = 0; k < n; k++) snprintf(hex + k * 3, 4, "%02X ", (uint8_t)v[off + k]);
                DLOG("  %s: hex[%02u] %s", label, (unsigned)off, hex);
            }
        #endif
        }

        void bootReport(bool rxOk, bool txOk) {
            Serial.println();
            DLOG("===== DmxLoRaComms boot report =====");
        #ifdef ARDUINO_ARCH_ESP32
            DLOG("chip   : %s rev.%d, %d core(s) @ %d MHz",
                 ESP.getChipModel(), (int)ESP.getChipRevision(), ESP.getChipCores(), ESP.getCpuFreqMHz());
            DLOG("flash  : %u MB   psram: %u kB", (unsigned)(ESP.getFlashChipSize() >> 20), (unsigned)(ESP.getPsramSize() >> 10));
        #endif
            DLOG("reset  : %s", resetReasonStr());
            DLOG("heap   : %lu free, %lu largest block",
                 (unsigned long)getFreeHeapSize(), (unsigned long)getContiguousFreeHeap());
            DLOG("pins   : RX=GPIO%d (%s)  TX=GPIO%d (%s)",
                 LORA_RX_PIN, rxOk ? "ok" : "ALREADY IN USE",
                 LORA_TX_PIN, txOk ? "ok" : "ALREADY IN USE");
            DLOG("config : dmxChannel=%d  shouldDoLoraSetup=%s", dmxChannel, shouldDoLoraSetup ? "yes" : "no");
            DLOG("wifi   : %u network(s) configured", (unsigned)multiWiFi.size());
            for (unsigned i = 0; i < multiWiFi.size(); i++) {
                const uint8_t* b = multiWiFi[i].bssid;
                bool pinned = false;
                for (int k = 0; k < 6; k++) if (b[k]) { pinned = true; break; }
                DLOG("  [%u] ssid=\"%s\" pass=%u chars  staticIP=%s  bssid=%s",
                     i, multiWiFi[i].clientSSID, (unsigned)strlen(multiWiFi[i].clientPass),
                     multiWiFi[i].staticIP.toString().c_str(),
                     pinned ? "PINNED (see next line)" : "any");
                if (pinned)
                    DLOG("  [%u] !! pinned to %02X:%02X:%02X:%02X:%02X:%02X - if that BSSID is not on air, association fails",
                         i, b[0], b[1], b[2], b[3], b[4], b[5]);
                inspect("ssid", multiWiFi[i].clientSSID, sizeof(multiWiFi[i].clientSSID));
                inspect("pass", multiWiFi[i].clientPass, sizeof(multiWiFi[i].clientPass));
                {   size_t pl = strlen(multiWiFi[i].clientPass);
                    if (pl > 0 && pl < 8)
                        DLOG("  !! WPA2 requires 8-63 chars - %u is too short, the AP will never accept it", (unsigned)pl);
                }
            }
            DLOG("mac    : %s", WiFi.macAddress().c_str());
        #ifdef ARDUINO_ARCH_ESP32
            {   // WLED never calls esp_wifi_set_country(), so this is the IDF
                // default. "01" = world-safe: ch 1-11 active, 12-13 passive only.
                wifi_country_t c;
                if (esp_wifi_get_country(&c) == ESP_OK)
                    DLOG("country: \"%.2s\" channels %u-%u, policy=%s",
                         c.cc, c.schan, c.schan + c.nchan - 1,
                         c.policy == WIFI_COUNTRY_POLICY_AUTO ? "AUTO" : "MANUAL");
            }
        #endif
            DLOG("====================================");
        }

        void heartbeat() {
            if (millis() - beatTime < 5000) return;
            uint32_t dt = millis() - beatTime;
            beatTime = millis();

            const char* net = Network.isConnected() ? "CONNECTED" : (apActive ? "AP mode" : "disconnected");
            long rssi = Network.isConnected() ? WiFi.RSSI() : 0;

            DLOG("beat | wifi=%s(st=%d,disc=%u) ssid=\"%s\" ap=%d rssi=%ld tx=%d/%d ip=%s gw=%s | heap=%lu frag-max=%lu | rx=%lu(+%lu) lines=%lu badjson=%lu dup=%lu | loop=%lu iter in %lums, worst %luus",
                 net, (int)WiFi.status(), (unsigned)wifiDiscCount,
                 Network.isConnected() ? WiFi.SSID().c_str() : "-", (int)apActive, rssi,
                 (int)WiFi.getTxPower(), (int)txPower,
                 Network.isConnected() ? WiFi.localIP().toString().c_str() : "-",
                 Network.isConnected() ? WiFi.gatewayIP().toString().c_str() : "-",
                 (unsigned long)getFreeHeapSize(), (unsigned long)getContiguousFreeHeap(),
                 (unsigned long)totalBytes, (unsigned long)bytesSinceBeat,
                 (unsigned long)totalLines, (unsigned long)jsonErrors, (unsigned long)dupFrames,
                 (unsigned long)loopIters, (unsigned long)dt, (unsigned long)maxLoopUs);

            if (loopIters < 50)
                DLOG("!! only %lu loop passes in %lums - the WLED main loop is being starved by something", (unsigned long)loopIters, (unsigned long)dt);
            if (getContiguousFreeHeap() < 15360)
                DLOG("!! largest free block %lu < 15k - WLED will reset segments and force a WiFi reconnect if this persists 45s",
                     (unsigned long)getContiguousFreeHeap());
            if (!Network.isConnected() && millis() > 45000 && !sweepReported) {
                sweepReported = true;
                DLOG("  SWEEP  : tx=%d (%.1f dBm)  NEVER CONNECTED in 45s  retries=%u",
                     (int)WiFi.getTxPower(), WiFi.getTxPower() / 4.0, (unsigned)wifiDiscCount);
            }
            if (!everReceived && millis() > 20000)
                DLOG("!! nothing ever received on GPIO%d since boot", LORA_RX_PIN);

            bytesSinceBeat = 0; loopIters = 0; maxLoopUs = 0;
        }
#endif // DMXLORA_DEBUG

#if DMXLORA_DEBUG
        // ---- WiFi event capture ---------------------------------------------
        // The disconnect "reason" code is the single most diagnostic number
        // available: it separates "cannot see the AP at all" (RF / antenna /
        // power / wrong band) from "AP rejected us" (credentials).
        static volatile uint8_t  wifiReason;
        static volatile uint32_t wifiReasonAt;
        static volatile uint16_t wifiDiscCount;
        static volatile bool     wifiReasonNew;

        static void onWiFiEvent(arduino_event_id_t ev, arduino_event_info_t info) {
            if (ev == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) {
                wifiReason    = info.wifi_sta_disconnected.reason;
                wifiReasonAt  = millis();
                wifiDiscCount++;
                wifiReasonNew = true;
            }
        }

        static const char* reasonStr(uint8_t r) {
            switch (r) {
                case 1:   return "UNSPECIFIED";
                case 2:   return "AUTH_EXPIRE";
                case 4:   return "ASSOC_EXPIRE";
                case 8:   return "ASSOC_LEAVE (AP kicked us)";
                case 39:  return "TIMEOUT -> association timed out (marginal link / low TX power)";
                case 15:  return "4WAY_HANDSHAKE_TIMEOUT -> WRONG PASSWORD (or weak signal)";
                case 201: return "NO_AP_FOUND -> SSID not seen at all (RF/antenna/power, 5GHz-only, or wrong SSID)";
                case 202: return "AUTH_FAIL -> WRONG PASSWORD";
                case 203: return "ASSOC_FAIL";
                case 204: return "HANDSHAKE_TIMEOUT";
                case 205: return "CONNECTION_FAIL";
                default:  return "see esp_wifi_types.h";
            }
        }

        void reportWiFiReason() {
            if (!wifiReasonNew) return;
            wifiReasonNew = false;
            DLOG("!! WiFi disconnect #%u at %lums, reason=%u (%s)",
                 (unsigned)wifiDiscCount, (unsigned long)wifiReasonAt,
                 (unsigned)wifiReason, reasonStr(wifiReason));
        }
#endif

#if DMXLORA_DEBUG
        // ---- One-shot diagnostic scan ---------------------------------------
        // Runs once, only if we still are not connected after 25s (by which
        // point WLED has already given up and opened its AP). Async, so it never
        // blocks. Reports whether the configured SSID is visible at all, how
        // strong it is, and critically what auth mode it advertises.
        uint8_t  scanState = 0;   // 0=waiting 1=running 2=done
        uint8_t  scanTries = 0;
        uint32_t scanStarted = 0;
        uint32_t scanAt = 25000;  // first attempt at 25s

        static const char* authStr(wifi_auth_mode_t a) {
            switch (a) {
                case WIFI_AUTH_OPEN:            return "OPEN";
                case WIFI_AUTH_WEP:             return "WEP";
                case WIFI_AUTH_WPA_PSK:         return "WPA-PSK";
                case WIFI_AUTH_WPA2_PSK:        return "WPA2-PSK";
                case WIFI_AUTH_WPA_WPA2_PSK:    return "WPA/WPA2-PSK";
                case WIFI_AUTH_WPA2_ENTERPRISE: return "WPA2-ENTERPRISE";
                case WIFI_AUTH_WPA3_PSK:        return "WPA3-PSK";
                case WIFI_AUTH_WPA2_WPA3_PSK:   return "WPA2/WPA3-PSK";
                case WIFI_AUTH_WAPI_PSK:        return "WAPI-PSK";
                default:                        return "?";
            }
        }

        void diagScan() {
            if (scanState == 2 || Network.isConnected()) return;

            if (scanState == 0) {
                if (millis() < scanAt) return;
                DLOG("--- starting diagnostic scan (attempt %u) ---", (unsigned)(scanTries + 1));
                WiFi.scanNetworks(true, true);   // async, include hidden
                scanState   = 1;
                scanStarted = millis();
                return;
            }

            int n = WiFi.scanComplete();
            if (n == WIFI_SCAN_RUNNING) {
                // WLED's own reconnect attempts abort an in-flight scan, so give up
                // after 15s rather than waiting silently forever.
                if (millis() - scanStarted > 15000) {
                    DLOG("!! scan still running after 15s - WLED's reconnect attempts keep aborting it. Retrying (%u).", (unsigned)scanTries);
                    WiFi.scanDelete();
                    scanState = (scanTries++ < 3) ? 0 : 2;
                    scanAt = millis() + 10000;
                }
                return;
            }
            if (n == WIFI_SCAN_FAILED) {
                DLOG("!! scan FAILED (aborted by a reconnect attempt, or softAP is holding the radio). Retry %u.", (unsigned)scanTries);
                WiFi.scanDelete();
                scanState = (scanTries++ < 3) ? 0 : 2;
                scanAt = millis() + 10000;
                if (scanState == 2) DLOG("!! giving up on the diagnostic scan. Note ap=1 means softAP is sharing the radio, which hampers STA scan AND association.");
                return;
            }
            scanState = 2;

            DLOG("scan found %d AP(s):", n);
            bool found = false;
            for (int i = 0; i < n; i++) {
                bool mine = false;
                for (unsigned k = 0; k < multiWiFi.size(); k++)
                    if (!strcmp(WiFi.SSID(i).c_str(), multiWiFi[k].clientSSID)) mine = true;
                if (mine) found = true;
                DLOG("  %-32s ch%-3d %4ddBm  %-16s %s%s",
                     WiFi.SSID(i).length() ? WiFi.SSID(i).c_str() : "<hidden>",
                     WiFi.channel(i), WiFi.RSSI(i), authStr(WiFi.encryptionType(i)),
                     WiFi.BSSIDstr(i).c_str(), mine ? "   <<< CONFIGURED" : "");
                if (mine) {
                    wifi_auth_mode_t a = WiFi.encryptionType(i);
                    if (a == WIFI_AUTH_WPA3_PSK || a == WIFI_AUTH_WPA2_WPA3_PSK)
                        DLOG("  !! this AP advertises WPA3. arduino-esp32 2.0.x often fails WPA3/PMF-required with reason=2. Try forcing the AP to WPA2-PSK and turning off 'require PMF / 802.11w'.");
                    if (WiFi.RSSI(i) < -80)
                        DLOG("  !! signal %ddBm is very weak - auth frames time out at this level (reason=2).", WiFi.RSSI(i));
                }
            }
            if (!found)
                DLOG("  !! none of the configured SSIDs were seen in this scan (note: a scan while the WLED AP is up can miss APs on other channels).");
            WiFi.scanDelete();
            DLOG("--- scan done ---");
        }
#endif

        void handleLine(const char* line, uint16_t len) {
            totalLines++;
            StaticJsonDocument<512> doc;
            DeserializationError err = deserializeJson(doc, line);
            if (err) {
                jsonErrors++;
            #if DMXLORA_DEBUG
                dumpRaw(line, len);
            #endif
                return;
            }
            JsonObject obj = doc.as<JsonObject>();
            if (obj.isNull()) return;

            uint32_t hash = obj["hash"] | 0UL;
            if (hash != 0 && hash == lastHash) { dupFrames++; return; }
            lastHash = hash;

            char channelKey[8];
            snprintf(channelKey, sizeof(channelKey), "%d", dmxChannel);
            if (!obj.containsKey(channelKey)) {
                DLOG("frame ok but no key \"%s\" in it", channelKey);
                return;
            }

            uint8_t presetId = obj[channelKey].as<uint8_t>();
            if (presetId == 0 || presetId == currentPreset) return;

            DLOG("applying preset %u (DMX ch %d)", presetId, dmxChannel);
            applyPreset(presetId, CALL_MODE_DIRECT_CHANGE);
            currentPreset = presetId;
        }

    public:
    void setup() override {
        // No Serial.begin() here - WLED already did it in WLED::setup().
        bool rxOk = PinManager::allocatePin(LORA_RX_PIN, false, PinOwner::UM_Unspecified);
        bool txOk = PinManager::allocatePin(LORA_TX_PIN, true,  PinOwner::UM_Unspecified);

    #if DMXLORA_DEBUG
        WiFi.onEvent(onWiFiEvent, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
        bootReport(rxOk, txOk);
    #endif

        if (!rxOk || !txOk) {
            if (rxOk) PinManager::deallocatePin(LORA_RX_PIN, PinOwner::UM_Unspecified);
            if (txOk) PinManager::deallocatePin(LORA_TX_PIN, PinOwner::UM_Unspecified);
            DLOG("ABORT: pin conflict, usermod disabled. Move the LED output off GPIO%d.", LORA_RX_PIN);
            return;
        }

        LORA_SERIAL.setRxBufferSize(1024);
        LORA_SERIAL.begin(9600, SERIAL_8N1, LORA_RX_PIN, LORA_TX_PIN);
        LORA_SERIAL.setTimeout(0);
        serialReady = true;
        beatTime = millis();

        if (shouldDoLoraSetup) { cfgStep = CFG_WAIT_BOOT; cfgStepStart = millis(); }

        DLOG("setup() returning - WLED can now start WiFi.");
    }

    void connected() override {
        wasConnected = true;
    #if DMXLORA_DEBUG
        IPAddress ip = WiFi.localIP(), gw = WiFi.gatewayIP(), sn = WiFi.subnetMask();
        DLOG("*** WiFi CONNECTED at %lums ***", millis());
        DLOG("  ssid   : \"%s\"  bssid=%s  ch=%d  rssi=%ld",
             WiFi.SSID().c_str(), WiFi.BSSIDstr().c_str(), WiFi.channel(), (long)WiFi.RSSI());
        DLOG("  ip     : %s   gw: %s   mask: %s   dns: %s",
             ip.toString().c_str(), gw.toString().c_str(),
             sn.toString().c_str(), WiFi.dnsIP().toString().c_str());
        // Note: connected() fires before WLED disables the softAP, so apActive is
        // normally still true here. Check the next heartbeat's ap= for the truth.
        DLOG("  ap     : %s (normal at this instant; see ap= in the next beat)",
             apActive ? "up" : "off");
        DLOG("  SWEEP  : tx=%d (%.1f dBm)  connected_at=%lums  retries=%u  rssi=%ld",
             (int)WiFi.getTxPower(), WiFi.getTxPower() / 4.0,
             millis(), (unsigned)wifiDiscCount, (long)WiFi.RSSI());
        // Static IP belonging to a different network than the one we joined is
        // the classic "connected but unreachable" case.
        uint32_t i = (uint32_t)ip, g = (uint32_t)gw, m = (uint32_t)sn;
        if (g == 0) {
            DLOG("  !! gateway is 0.0.0.0 - no route off this subnet");
        } else if ((i & m) != (g & m)) {
            DLOG("  !! GATEWAY %s IS NOT ON THE SAME SUBNET AS %s (mask %s)",
                 gw.toString().c_str(), ip.toString().c_str(), sn.toString().c_str());
            DLOG("  !! this static IP belongs to a different network than \"%s\". Clear the static IP/GW for this entry to use DHCP.",
                 WiFi.SSID().c_str());
        }
    #endif
    }

    void loop() override {
        if (!serialReady) {
        #if DMXLORA_DEBUG
            loopIters++; reportWiFiReason(); diagScan(); heartbeat();   // keep reporting even when disabled
        #endif
            return;
        }
    #if DMXLORA_DEBUG
        uint32_t t0 = micros();
        loopIters++;
        if (wasConnected && !Network.isConnected()) {
            DLOG("!! WiFi DROPPED (heap=%lu, frag-max=%lu, rx=%lu)",
                 (unsigned long)getFreeHeapSize(), (unsigned long)getContiguousFreeHeap(), (unsigned long)totalBytes);
            wasConnected = false;
        }
    #endif

        handleLoraConfig();

        uint16_t budget = MAX_BYTES_PER_LOOP;
        while (budget-- && LORA_SERIAL.available()) {
            char c = (char)LORA_SERIAL.read();
            totalBytes++; bytesSinceBeat++; everReceived = true;
            if (c == '\n' || c == '\r') {
                if (rxLen == 0) continue;
                rxBuf[rxLen] = '\0';
                uint16_t len = rxLen; rxLen = 0;
                handleLine(rxBuf, len);
            } else if (rxLen < RX_BUF_SIZE - 1) {
                rxBuf[rxLen++] = c;
            } else {
                DLOG("rx overflow, discarding %u bytes", rxLen);
                rxLen = 0;
            }
        }

    #if DMXLORA_DEBUG
        uint32_t dt = micros() - t0;
        if (dt > maxLoopUs) maxLoopUs = dt;
        reportWiFiReason();
        diagScan();
        heartbeat();
    #endif
    }

    void addToConfig(JsonObject& root) override {
        JsonObject top = root.createNestedObject("DMX LoRaComms");
        top["dmxChannel"]        = dmxChannel;
        top["shouldDoLoraSetup"] = shouldDoLoraSetup;
    }

    bool readFromConfig(JsonObject& root) override {
        JsonObject top = root["DMX LoRaComms"];
        bool ok = !top.isNull();
        ok &= getJsonValue(top["dmxChannel"],        dmxChannel,        0 /*default*/);
        ok &= getJsonValue(top["shouldDoLoraSetup"], shouldDoLoraSetup, true /*default*/);
        return ok;
    }

    uint16_t getId() override { return USERMOD_ID_UNSPECIFIED; }
};

#if DMXLORA_DEBUG
volatile uint8_t  DmxLoRaComms::wifiReason    = 0;
volatile uint32_t DmxLoRaComms::wifiReasonAt  = 0;
volatile uint16_t DmxLoRaComms::wifiDiscCount = 0;
volatile bool     DmxLoRaComms::wifiReasonNew = false;
#endif

static DmxLoRaComms dmx_lora_comms;
REGISTER_USERMOD(dmx_lora_comms);
