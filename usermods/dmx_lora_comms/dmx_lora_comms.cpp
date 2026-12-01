#include <Arduino.h>
#include "wled.h"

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

        bool serialReady        = false;   // LORA_SERIAL.begin() succeeded

        // ---- Non-blocking receive accumulator ----------------------------------
        // Never use readString()/readStringUntil() on this port: both block until
        // _timeout ms of COMPLETE silence. With a LoRa peer streaming DMX frames
        // that silence never happens, so they never return. Doing that inside
        // setup() hangs WLED::setup() before WiFi is ever initialised.
        static constexpr size_t RX_BUF_SIZE = 512;
        char     rxBuf[RX_BUF_SIZE];
        uint16_t rxLen = 0;

        // Cap work per loop() iteration so a fast/garbage stream can never starve
        // the WLED main loop (handleConnection(), strip.service(), ...).
        static constexpr uint16_t MAX_BYTES_PER_LOOP = 256;

        // ---- Non-blocking AT configuration state machine -----------------------
        // Runs from loop() after boot instead of blocking setup() for ~10 seconds.
        enum CfgStep : uint8_t {
            CFG_IDLE = 0,     // nothing to do / finished
            CFG_WAIT_BOOT,    // let the module settle after power-up
            CFG_DEFAULT,      // AT+DEFAULT
            CFG_ENTER_CMD,    // +++
            CFG_SF7,          // AT+SF7
            CFG_EXIT_CMD,     // +++
            CFG_DONE
        };
        CfgStep  cfgStep      = CFG_IDLE;
        uint32_t cfgStepStart = 0;

        // How long to wait after entering each step before moving to the next.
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

        void enterCfgStep(CfgStep s) {
            cfgStep      = s;
            cfgStepStart = millis();
            switch (s) {
                case CFG_DEFAULT:   LORA_SERIAL.println(F("AT+DEFAULT")); break;
                case CFG_ENTER_CMD: LORA_SERIAL.println(F("+++"));        break;
                case CFG_SF7:       LORA_SERIAL.println(F("AT+SF7"));     break;
                case CFG_EXIT_CMD:  LORA_SERIAL.println(F("+++"));        break;
                case CFG_DONE:
                    Serial.println(F("[DmxLoRaComms] LoRa config sequence completed."));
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

        // ---- One complete line received ----------------------------------------
        void handleLine(const char* line) {
            // Stack-allocated: no heap churn in the hot path. Repeated
            // DynamicJsonDocument(1024) allocations fragment the contiguous heap
            // that WLED watches, and below MIN_HEAP_SIZE for 45s WLED resets the
            // strip and sets forceReconnect, dropping WiFi.
            StaticJsonDocument<512> doc;
            DeserializationError err = deserializeJson(doc, line);
            if (err) {
                DEBUG_PRINTF_P(PSTR("[DmxLoRaComms] bad JSON (%s)\n"), err.c_str());
                return;
            }

            JsonObject obj = doc.as<JsonObject>();
            if (obj.isNull()) return;

            uint32_t hash = obj["hash"] | 0UL;
            if (hash != 0 && hash == lastHash) return;   // duplicate frame
            lastHash = hash;

            char channelKey[8];
            snprintf(channelKey, sizeof(channelKey), "%d", dmxChannel);
            if (!obj.containsKey(channelKey)) return;

            uint8_t presetId = obj[channelKey].as<uint8_t>();
            if (presetId == 0 || presetId == currentPreset) return;

            Serial.printf("[DmxLoRaComms] preset %u on DMX ch %d\n", presetId, dmxChannel);
            applyPreset(presetId, CALL_MODE_DIRECT_CHANGE);  // queued, non-blocking
            currentPreset = presetId;
        }

    public:
    void setup() override {
        // Do NOT call Serial.begin() here - WLED already did it in WLED::setup().

        // GPIO16 is DEFAULT_LED_PIN on ESP32 (const.h) and beginStrip() runs
        // before usermod setup, so this can legitimately fail. If it does, bail
        // out instead of stealing the pin from the LED bus via the GPIO matrix.
        bool rxOk = PinManager::allocatePin(LORA_RX_PIN, false, PinOwner::UM_Unspecified); // input
        bool txOk = PinManager::allocatePin(LORA_TX_PIN, true,  PinOwner::UM_Unspecified); // output
        if (!rxOk || !txOk) {
            if (rxOk) PinManager::deallocatePin(LORA_RX_PIN, PinOwner::UM_Unspecified);
            if (txOk) PinManager::deallocatePin(LORA_TX_PIN, PinOwner::UM_Unspecified);
            Serial.printf("[DmxLoRaComms] GPIO%d/%d already in use - usermod disabled. Move the LED output off GPIO%d.\n",
                          LORA_RX_PIN, LORA_TX_PIN, LORA_RX_PIN);
            return;
        }

        LORA_SERIAL.setRxBufferSize(1024);
        LORA_SERIAL.begin(9600, SERIAL_8N1, LORA_RX_PIN, LORA_TX_PIN);
        LORA_SERIAL.setTimeout(0);   // belt and braces: no blocking Stream reads
        serialReady = true;

        // Kick off the AT sequence asynchronously - setup() returns immediately so
        // WLED can get to WiFi.mode()/findWiFi() without a multi-second stall.
        if (shouldDoLoraSetup) {
            cfgStep      = CFG_WAIT_BOOT;
            cfgStepStart = millis();
        }

        Serial.println(F("[DmxLoRaComms] LR02 receiver ready."));
    }

    void loop() override {
        if (!serialReady) return;

        handleLoraConfig();

        uint16_t budget = MAX_BYTES_PER_LOOP;
        while (budget-- && LORA_SERIAL.available()) {
            char c = (char)LORA_SERIAL.read();
            if (c == '\n' || c == '\r') {
                if (rxLen == 0) continue;            // empty line / CRLF pair
                rxBuf[rxLen] = '\0';
                rxLen = 0;
                handleLine(rxBuf);
            } else if (rxLen < RX_BUF_SIZE - 1) {
                rxBuf[rxLen++] = c;
            } else {
                rxLen = 0;                           // overflow: resync on next EOL
            }
        }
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
        return ok;  // false -> WLED writes defaults to disk
    }

    uint16_t getId() override { return USERMOD_ID_UNSPECIFIED; }
};

static DmxLoRaComms dmx_lora_comms;
REGISTER_USERMOD(dmx_lora_comms);
