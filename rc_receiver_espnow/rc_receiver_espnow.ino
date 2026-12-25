// =============================================================================
// RC RECEIVER — ESP-NOW v1.1
// Board: Tenstar Robot ESP32-C3 SuperMini (single-core RISC-V, 4MB flash)
//
// Features:
//   • ESP-NOW channel receive (10 channels from TX)
//   • Pairing mode — hold BOOT button 2s OR no saved TX MAC
//   • 6 PWM servo outputs
//   • Failsafe — servos go to FAILSAFE_US on signal loss (500ms timeout), while
//     unpaired / pairing, and from the moment they are attached at power-up
//   • Status LED (active LOW — GPIO8 on C3 SuperMini)
//   • MAC address saved to NVS
//
// Arduino IDE settings:
//   Board            : ESP32C3 Dev Module
//   USB CDC On Boot  : Enabled
//   Flash Size       : 4MB
//   CPU Frequency    : 160MHz
//
// Required library:
//   ESP32Servo by Kevin Harrington (latest)
//
// Tenstar C3 SuperMini pinout notes:
//   GPIO 8  = blue LED, active LOW (LOW=on, HIGH=off)   [strapping pin]
//   GPIO 9  = BOOT button (active LOW)                  [strapping pin]
//   GPIO 2  = strapping pin (used as servo output — fine, servo input is not driven at boot)
//   GPIO 18/19 = native USB (not exposed on the SuperMini header)
//   ADC1 is GPIO 0-4. GPIO 0 is the only ADC1 pin not used by a servo -> battery sense.
//   GPIO 5 is ADC2 — never use it for analog.
//   The C3 has 6 LEDC channels — exactly enough for 6 servos. Do not add LEDC users.
//
// Servo pin mapping (default CH_MAP):
//   GPIO1 ← CH1 Aileron, GPIO2 ← CH2 Elevator, GPIO3 ← CH3 Throttle,
//   GPIO4 ← CH4 Rudder,  GPIO5 ← CH7 ARM,      GPIO7 ← CH8 RTH
// =============================================================================

#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_now.h>
#include <esp_mac.h>
#include <Preferences.h>
#include <ESP32Servo.h>
#include <esp_task_wdt.h>

// =============================================================================
// CONFIGURATION
// =============================================================================
#define LED_PIN         8       // active LOW — LOW=on, HIGH=off
#define PAIR_BTN_PIN    9       // BOOT button, active LOW
#define SERVO_COUNT     6
#define FAILSAFE_MS     500
#define ESPNOW_CHANNEL  1       // must match TX ESPNOW_CHANNEL in config.h
#define CH_MIN          1000
#define CH_MID          1500
#define CH_MAX          2000

// Optional RX battery voltage measurement.
// Vbat → 100k → GPIO0 → 47k → GND. Max Vbat = 3.3 * (100+47)/47 = ~10.3V (safe for 2S).
// MUST be an ADC1 pin (GPIO 0-4 on C3) and MUST NOT be a servo pin. Set -1 to disable.
#define RX_VBAT_PIN     0
#define RX_VDIV_RATIO   3.128f  // (100+47)/47

constexpr uint8_t SERVO_PINS[SERVO_COUNT] = { 1, 2, 3, 4, 5, 7 };

constexpr bool pinIsServo(int pin) {
    for (int i = 0; i < SERVO_COUNT; i++) if (SERVO_PINS[i] == pin) return true;
    return false;
}
// analogRead() on a pin detaches its PWM output — a shared pin silently kills that servo.
static_assert(!pinIsServo(RX_VBAT_PIN), "RX_VBAT_PIN must not be one of SERVO_PINS");

// Channel→Servo mapping: which TX channel drives each servo output
// Index = servo slot (0..SERVO_COUNT-1), value = channel index (0..9)
// CH index: 0=AIL 1=ELE 2=THR 3=RUD 4=FM 5=CAM 6=ARM 7=RTH 8=PotA 9=PotB
const uint8_t CH_MAP[SERVO_COUNT] = { 0, 1, 2, 3, 6, 7 };

// Throttle output on signal loss. CH_MIN suits aircraft (motor off). On a car/boat with a
// forward/reverse ESC, CH_MIN is FULL REVERSE — use CH_MID there.
#define FAILSAFE_THROTTLE_US  CH_MIN

// Output when there is no valid signal, and the position servos are attached at.
const uint16_t FAILSAFE_US[SERVO_COUNT] = {
    CH_MID,  // CH1 Aileron   — centre
    CH_MID,  // CH2 Elevator  — centre
    FAILSAFE_THROTTLE_US,  // CH3 Throttle — see above
    CH_MID,  // CH4 Rudder    — centre
    CH_MIN,  // CH7 ARM       — disarmed
    CH_MIN,  // CH8 RTH       — off
};

// =============================================================================
// TYPES — all at top (Arduino IDE preprocessor requirement)
// =============================================================================
enum PktType : uint8_t {
    PTYPE_DATA      = 0x01,
    PTYPE_PAIR_REQ  = 0x10,
    PTYPE_PAIR_ACK  = 0x11,
    PTYPE_PAIR_DONE = 0x12,
    PTYPE_TELEMETRY = 0x20,
};

enum RxState : uint8_t { RX_NORMAL, RX_PAIRING, RX_FAILSAFE };

// Wire formats — MUST be byte-identical to the TX definitions.
struct __attribute__((packed)) TelemetryPkt {
    PktType  type;
    int8_t   rssi;       // last received packet RSSI (dBm)
    uint8_t  lq;         // link quality 0-100%
    uint16_t rxVoltage;  // mV (0 if not measuring)
    uint8_t  rxArmed;    // 1 if ARM channel active
    int8_t   rxTemp;     // reserved
};

struct __attribute__((packed)) EspNowPkt {
    PktType type;
    uint8_t mac[6];
    uint8_t data[20];
};
// Pairing packets only send type+mac, not the unused data[20] field
#define PAIR_PKT_SIZE (sizeof(PktType) + 6)

struct __attribute__((packed)) ChannelPkt {
    uint8_t  seq;           // increments every packet — gaps = dropped packets
    uint16_t channels[10];  // CH1-CH10, raw microsecond values 1000-2000
};

struct __attribute__((packed)) EspNowDataPkt {
    PktType    type;       // always PTYPE_DATA
    ChannelPkt ch;
};

static_assert(sizeof(TelemetryPkt)   == 7,  "TelemetryPkt layout changed — update TX too");
static_assert(sizeof(ChannelPkt)     == 21, "ChannelPkt layout changed — update TX too");
static_assert(sizeof(EspNowDataPkt)  == 22, "EspNowDataPkt layout changed — update TX too");

// =============================================================================
// GLOBAL STATE
// ESP-NOW callbacks run on the Wi-Fi task, loop() on the Arduino task. Anything both
// touch is volatile, and multi-field updates are guarded by dataMux.
// =============================================================================
static portMUX_TYPE dataMux = portMUX_INITIALIZER_UNLOCKED;

volatile RxState rxState   = RX_NORMAL;
volatile bool    paired    = false;
uint8_t          txMac[6]  = {0};

// Guarded by dataMux (written by callback, read by loop)
uint16_t           chData[10];
volatile uint32_t  lastPktMs   = 0;
volatile bool      gotPacket   = false;   // true only after a real DATA packet from our TX
volatile uint16_t  windowRx    = 0;       // packets received this LQ window
volatile uint16_t  windowDrop  = 0;       // packets missed (sequence gaps) this LQ window

// Callback-only / benign
volatile int8_t    lastRssi      = 0;
uint8_t            lastSeq       = 0;
bool               seqInit       = false;
volatile uint16_t  droppedPkts   = 0;     // lifetime total, debug only
volatile uint32_t  lastAnyRecvMs = 0;     // ANY ESP-NOW packet — detects a wedged stack
volatile bool      everReceived  = false;
uint8_t            linkQuality   = 0;     // 0-100%
uint32_t           lqWindowMs    = 0;

// Pairing requests are only recorded in the callback; loop() acts on them.
volatile bool pairReqPending  = false;
volatile bool pairDonePending = false;
uint8_t       pendingReqMac[6]  = {0};
uint8_t       pendingDoneMac[6] = {0};
uint8_t       ackedMac[6]       = {0};   // the TX we sent PAIR_ACK to — only it may send PAIR_DONE
bool          ackedValid        = false;

uint32_t pairBtnMs    = 0;
bool     pairBtnHeld  = false;

Servo       servos[SERVO_COUNT];
uint16_t    lastServoUs[SERVO_COUNT];  // last value actually written — skip redundant writes
#define SERVO_SMOOTHING 1              // 1=EMA-smooth servo output, 0=raw passthrough
float       servoEma[SERVO_COUNT];     // EMA state, used only if SERVO_SMOOTHING
Preferences prefs;

// =============================================================================
// LED — active LOW
// =============================================================================
void ledOn()  { digitalWrite(LED_PIN, LOW);  }
void ledOff() { digitalWrite(LED_PIN, HIGH); }

// Blocking flash — only used at startup and after pairing completes
void ledFlash(uint8_t count, uint16_t onMs = 100, uint16_t offMs = 80) {
    for (uint8_t i = 0; i < count; i++) {
        esp_task_wdt_reset();
        ledOn();  delay(onMs);
        ledOff();
        if (i < count - 1) delay(offMs);
    }
}

// =============================================================================
// NVS
// =============================================================================
void saveTxMac() {
    prefs.begin("rc_rx", false);
    prefs.putBytes("txmac", txMac, 6);
    prefs.end();
    paired = true;
    Serial.println("[RX] TX MAC saved");
}

bool loadTxMac() {
    prefs.begin("rc_rx", true);
    size_t len = prefs.getBytesLength("txmac");
    if (len == 6) {
        prefs.getBytes("txmac", txMac, 6);
        prefs.end();
        bool allZero = true, allFF = true;
        for (int i = 0; i < 6; i++) {
            if (txMac[i] != 0x00) allZero = false;
            if (txMac[i] != 0xFF) allFF  = false;
        }
        return !allZero && !allFF;
    }
    prefs.end();
    return false;
}

void clearTxMac() {
    if (esp_now_is_peer_exist(txMac)) esp_now_del_peer(txMac);
    prefs.begin("rc_rx", false);
    prefs.remove("txmac");
    prefs.end();
    memset(txMac, 0, 6);
    paired = false;
    Serial.println("[RX] TX MAC cleared");
}

// =============================================================================
// SERVOS
// =============================================================================
// Only calls writeMicroseconds() when the value actually changed by more
// than a small threshold — avoids needless LEDC register writes every cycle.
const uint16_t SERVO_WRITE_THRESHOLD = 2; // microseconds

// Normal flight output: optionally EMA-smoothed.
void servosWrite(const uint16_t* us) {
    for (int i = 0; i < SERVO_COUNT; i++) {
        uint16_t target = constrain(us[i], CH_MIN, CH_MAX);

#if SERVO_SMOOTHING
        const float ALPHA = 0.4f; // higher = less smoothing, more responsive
        servoEma[i] = ALPHA * target + (1.0f - ALPHA) * servoEma[i];
        uint16_t outVal = (uint16_t)(servoEma[i] + 0.5f);
#else
        uint16_t outVal = target;
#endif

        if (abs((int)outVal - (int)lastServoUs[i]) >= SERVO_WRITE_THRESHOLD) {
            servos[i].writeMicroseconds(outVal);
            lastServoUs[i] = outVal;
        }
    }
}

// Failsafe output: immediate and exact — bypasses smoothing and the write threshold, so
// throttle really is at 1000us and there is no multi-hundred-ms ramp-down.
void servosFailsafe() {
    for (int i = 0; i < SERVO_COUNT; i++) {
        servoEma[i] = FAILSAFE_US[i];   // so recovery smooths up from failsafe, not from stale data
        if (lastServoUs[i] != FAILSAFE_US[i]) {
            servos[i].writeMicroseconds(FAILSAFE_US[i]);
            lastServoUs[i] = FAILSAFE_US[i];
        }
    }
}

void servosFromChannels(const uint16_t* ch) {
    uint16_t us[SERVO_COUNT];
    for (int i = 0; i < SERVO_COUNT; i++) {
        uint8_t c = CH_MAP[i];
        us[i] = (c < 10) ? ch[c] : CH_MID;
    }
    servosWrite(us);
}

// Attach every servo AT its failsafe position — never at centre (that would put
// throttle/ARM at 1500us for the whole boot sequence).
uint8_t servosInit() {
    uint8_t failCount = 0;
    for (int i = 0; i < SERVO_COUNT; i++) {
        bool ok = servos[i].attach(SERVO_PINS[i], CH_MIN, CH_MAX);
        Serial.printf("[RX] Servo %d (GPIO%d): %s\n", i, SERVO_PINS[i], ok ? "OK" : "FAILED");
        if (!ok) failCount++;
        servos[i].writeMicroseconds(FAILSAFE_US[i]);
        lastServoUs[i] = FAILSAFE_US[i];
        servoEma[i]    = FAILSAFE_US[i];
    }
    return failCount;
}

// =============================================================================
// TELEMETRY / PAIRING
// =============================================================================
void sendTelemetry(uint16_t armCh) {
    if (!paired || rxState != RX_NORMAL) return;

    uint16_t rxVoltage = 0;
#if RX_VBAT_PIN >= 0
    // analogReadMilliVolts uses the C3's factory ADC calibration (eFuse), unlike raw counts
    uint32_t mvSum = 0;
    for (int i = 0; i < 8; i++) mvSum += analogReadMilliVolts(RX_VBAT_PIN);
    rxVoltage = (uint16_t)((mvSum / 8.0f) * RX_VDIV_RATIO);
#endif

    TelemetryPkt pkt;
    pkt.type      = PTYPE_TELEMETRY;
    pkt.rssi      = lastRssi;
    pkt.lq        = linkQuality;
    pkt.rxVoltage = rxVoltage;
    pkt.rxArmed   = (armCh > 1700) ? 1 : 0;
    pkt.rxTemp    = 0;

    esp_now_send(txMac, (uint8_t*)&pkt, sizeof(TelemetryPkt));
}

void enterPairingMode() {
    rxState    = RX_PAIRING;
    ackedValid = false;
    servosFailsafe();   // a receiver in pairing mode is not flying anything
    Serial.println("[RX] *** PAIRING MODE ACTIVE — trigger pairing on TX now ***");
    Serial.println("[RX] LED blinks fast. On TX: Menu → Radio → UP button");
}

void sendPairAck(const uint8_t* toMac) {
    EspNowPkt pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.type = PTYPE_PAIR_ACK;
    uint8_t selfMac[6];
    esp_read_mac(selfMac, ESP_MAC_WIFI_STA);
    memcpy(pkt.mac, selfMac, 6);
    if (!esp_now_is_peer_exist(toMac)) {
        esp_now_peer_info_t peer = {};
        memcpy(peer.peer_addr, toMac, 6);
        peer.channel = ESPNOW_CHANNEL;
        peer.encrypt = false;
        esp_now_add_peer(&peer);
    }
    esp_now_send(toMac, (uint8_t*)&pkt, PAIR_PKT_SIZE);
    Serial.println("[RX] Sent PAIR_ACK");
}

// =============================================================================
// ESP-NOW
// =============================================================================
// Runs on the Wi-Fi task: keep it short. No NVS, no delay(), no esp_now_send,
// no peer changes — pairing steps are only recorded here and carried out by loop().
void onRecv(const esp_now_recv_info_t* info, const uint8_t* rawData, int len) {
    if (len < 1) return;
    lastAnyRecvMs = millis(); // any packet at all proves the radio stack is alive
    everReceived  = true;
    PktType type = (PktType)rawData[0];

    if (type == PTYPE_PAIR_REQ && rxState == RX_PAIRING && len >= 7) {
        if (!pairReqPending) {
            memcpy(pendingReqMac, info->src_addr, 6);
            pairReqPending = true;
        }

    } else if (type == PTYPE_PAIR_DONE && rxState == RX_PAIRING && len >= 7) {
        if (!pairDonePending) {
            memcpy(pendingDoneMac, info->src_addr, 6);  // trust the radio's source, not the payload
            pairDonePending = true;
        }

    } else if (type == PTYPE_DATA && len >= (int)sizeof(EspNowDataPkt)) {
        // Only our paired TX counts — checked BEFORE touching RSSI / LQ counters so
        // other nearby ESP-NOW traffic can't inflate them.
        if (!paired || memcmp(info->src_addr, txMac, 6) != 0) return;

        const EspNowDataPkt* pkt = (const EspNowDataPkt*)rawData;

        // Sequence gap detection. Small gaps = dropped packets; a big jump means the TX
        // restarted, which is not packet loss.
        uint16_t gap = 0;
        if (seqInit) {
            uint8_t d = (uint8_t)(pkt->ch.seq - (uint8_t)(lastSeq + 1)); // wrap-safe
            if (d > 0 && d < 128) gap = d;
        }
        lastSeq = pkt->ch.seq;
        seqInit = true;

        uint16_t tmp[10];
        memcpy(tmp, pkt->ch.channels, sizeof(tmp));
        lastRssi = (int8_t)info->rx_ctrl->rssi;

        portENTER_CRITICAL(&dataMux);
        memcpy(chData, tmp, sizeof(chData));
        lastPktMs = millis();
        gotPacket = true;
        windowRx  = windowRx + 1;
        windowDrop = windowDrop + gap;
        portEXIT_CRITICAL(&dataMux);
        droppedPkts = droppedPkts + gap;
        // rxState is NOT set here: loop() is the single source of truth for
        // FAILSAFE<->NORMAL, based on packet freshness.
    }
}

void onSend(const wifi_tx_info_t* info, esp_now_send_status_t status) {}

// Init ESP-NOW and register peers. Used at boot and for stack recovery.
bool espnowStart() {
    if (esp_now_init() != ESP_OK) return false;
    esp_now_register_send_cb(onSend);
    esp_now_register_recv_cb(onRecv);

    // Broadcast peer — needed to receive PAIR_REQ
    uint8_t broadcast[6] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};
    esp_now_peer_info_t bPeer = {};
    memcpy(bPeer.peer_addr, broadcast, 6);
    bPeer.channel = ESPNOW_CHANNEL;
    bPeer.encrypt = false;
    esp_now_add_peer(&bPeer);

    if (paired) {
        esp_now_peer_info_t txPeer = {};
        memcpy(txPeer.peer_addr, txMac, 6);
        txPeer.channel = ESPNOW_CHANNEL;
        txPeer.encrypt = false;
        esp_now_add_peer(&txPeer);
    }
    return true;
}

// =============================================================================
// SETUP
// =============================================================================
void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.println("\n=== RC Receiver ESP-NOW v1.1 (C3 SuperMini) ===");

    // Watchdog — reboots automatically if the main loop ever locks up.
    // arduino-esp32 3.x already runs the TWDT, so reconfigure it (init only as a fallback).
    esp_task_wdt_config_t wdtConfig = {
        .timeout_ms     = 3000,
        .idle_core_mask = 0,
        .trigger_panic  = true
    };
    if (esp_task_wdt_reconfigure(&wdtConfig) != ESP_OK) esp_task_wdt_init(&wdtConfig);
    esp_task_wdt_add(NULL);

    for (int i = 0; i < 10; i++) chData[i] = CH_MID;
    chData[2] = CH_MIN; chData[6] = CH_MIN; chData[7] = CH_MIN;

    // Servos FIRST, straight into failsafe, before any slow init or LED flashing
    uint8_t servoFailCount = servosInit();

    pinMode(LED_PIN,      OUTPUT);
    pinMode(PAIR_BTN_PIN, INPUT_PULLUP);
    ledOff();

#if RX_VBAT_PIN >= 0
    analogSetPinAttenuation(RX_VBAT_PIN, ADC_11db); // 0-~3.1V range, divider tops out ~2.7V
#endif

    // Brief boot flash
    ledFlash(2, 100, 80);

    if (servoFailCount > 0) {
        Serial.printf("[RX] WARNING: %d of %d servos failed to attach\n", servoFailCount, SERVO_COUNT);
        ledFlash(servoFailCount, 60, 60); // N fast flashes = N failed servos
    } else {
        Serial.println("[RX] All servos attached OK");
    }

    // Load paired TX MAC
    paired = loadTxMac();
    if (paired) {
        Serial.printf("[RX] Known TX: %02X:%02X:%02X:%02X:%02X:%02X\n",
            txMac[0],txMac[1],txMac[2],txMac[3],txMac[4],txMac[5]);
    } else {
        Serial.println("[RX] No saved TX — will enter pairing mode");
    }

    // Radio: fixed channel (must match TX), no modem power-save for lowest latency
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    esp_wifi_set_ps(WIFI_PS_NONE);
    esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);

    // ESP-NOW init — retry with backoff instead of halting forever.
    bool espNowReady = false;
    for (uint8_t attempt = 1; attempt <= 5; attempt++) {
        if (espnowStart()) { espNowReady = true; break; }
        Serial.printf("[RX] ESP-NOW init failed (attempt %d/5) — retrying...\n", attempt);
        esp_now_deinit();
        ledFlash(1, 80, 0);
        delay(300 * attempt);   // 300..1500ms, each < watchdog timeout
        esp_task_wdt_reset();
    }
    if (!espNowReady) {
        // Servos are already at failsafe, so a reboot is safe.
        Serial.println("[RX] ESP-NOW init FAILED after 5 attempts — rebooting");
        delay(100);
        ESP.restart();
    }

    uint8_t selfMac[6];
    esp_read_mac(selfMac, ESP_MAC_WIFI_STA);
    Serial.printf("[RX] Own MAC: %02X:%02X:%02X:%02X:%02X:%02X\n",
        selfMac[0],selfMac[1],selfMac[2],selfMac[3],selfMac[4],selfMac[5]);

    if (!paired) {
        enterPairingMode();
    } else {
        // Not "fresh" until the first real packet arrives (gotPacket) -> failsafe outputs until then
        rxState = RX_FAILSAFE;
        Serial.println("[RX] Ready — hold BOOT 2s to re-pair");
    }
}

// =============================================================================
// LOOP
// =============================================================================
static uint32_t lastLedMs    = 0;
static bool     ledState     = false;
static uint32_t lastPrintMs  = 0;
static uint32_t lastTelemMs  = 0;
static uint32_t tServo       = 0;
static uint32_t silenceCheckMs = 0;

void loop() {
    uint32_t now = millis();

    // ── Pairing steps recorded by the ESP-NOW callback ───────────────────────────
    if (pairReqPending) {
        uint8_t m[6];
        memcpy(m, pendingReqMac, 6);
        pairReqPending = false;
        if (rxState == RX_PAIRING) {
            sendPairAck(m);
            memcpy(ackedMac, m, 6);
            ackedValid = true;
        }
    }
    if (pairDonePending) {
        uint8_t m[6];
        memcpy(m, pendingDoneMac, 6);
        pairDonePending = false;
        // Only the TX we ACKed may complete pairing
        if (rxState == RX_PAIRING && ackedValid && memcmp(m, ackedMac, 6) == 0) {
            memcpy(txMac, m, 6);
            saveTxMac();
            portENTER_CRITICAL(&dataMux);
            gotPacket  = false;
            windowRx   = 0;
            windowDrop = 0;
            portEXIT_CRITICAL(&dataMux);
            seqInit  = false;
            rxState  = RX_FAILSAFE;   // flips to NORMAL on the first real packet
            Serial.printf("[RX] Paired! TX: %02X:%02X:%02X:%02X:%02X:%02X\n",
                txMac[0],txMac[1],txMac[2],txMac[3],txMac[4],txMac[5]);
            servosFailsafe();
            ledFlash(3, 150, 100);
        }
    }

    // ── BOOT button — hold 2s during operation to re-enter pairing ──────────────
    if (!digitalRead(PAIR_BTN_PIN)) {
        if (!pairBtnHeld) {
            pairBtnMs   = now;
            pairBtnHeld = true;
            Serial.println("[RX] BOOT held — release within 2s to cancel...");
        }
        if (pairBtnHeld && (now - pairBtnMs) > 2000) {
            servosFailsafe();           // go to failsafe BEFORE doing anything slow
            clearTxMac();
            portENTER_CRITICAL(&dataMux);
            gotPacket = false;
            portEXIT_CRITICAL(&dataMux);
            seqInit = false;
            enterPairingMode();
            pairBtnHeld = false;
        }
    } else {
        pairBtnHeld = false;
    }

    // ── Snapshot shared data (callback may update it at any moment) ──────────────
    uint16_t ch[10];
    uint32_t lastPkt;
    bool     got;
    portENTER_CRITICAL(&dataMux);
    memcpy(ch, chData, sizeof(ch));
    lastPkt = lastPktMs;
    got     = gotPacket;
    portEXIT_CRITICAL(&dataMux);

    // Signed compare: the callback can set lastPktMs after `now` was read above.
    bool signalFresh = paired && got && ((int32_t)(now - lastPkt) <= (int32_t)FAILSAFE_MS);

    // Single source of truth for NORMAL <-> FAILSAFE (PAIRING is left only via pairing completion)
    if (paired && rxState != RX_PAIRING) {
        if (signalFresh && rxState == RX_FAILSAFE) {
            rxState = RX_NORMAL;
            Serial.println("[RX] Signal restored");
        } else if (!signalFresh && rxState == RX_NORMAL) {
            rxState = RX_FAILSAFE;
            Serial.println("[RX] FAILSAFE");
        }
    }

    // ── Servo update, 50Hz. Anything other than a fresh paired signal -> failsafe ─
    if (now - tServo >= 20) {
        tServo = now;
        if (signalFresh) servosFromChannels(ch);
        else             servosFailsafe();
    }

    // ── LED blink pattern ─────────────────────────────────────────────────────
    // PAIRING  : fast 250ms — searching
    // FAILSAFE : medium 300ms — signal lost
    // NORMAL   : slow 1200ms — all good
    uint32_t blinkRate;
    RxState st = rxState;
    if      (st == RX_PAIRING)  blinkRate = 250;
    else if (st == RX_FAILSAFE) blinkRate = 300;
    else                        blinkRate = 1200;

    if (now - lastLedMs > blinkRate) {
        lastLedMs = now;
        ledState  = !ledState;
        ledState ? ledOn() : ledOff();
    }

    // ── Link quality — received vs. missed packets (by sequence number) ────────────
    // Independent of the TX rate (25/50/100 Hz), unlike a fixed "expect 50/s".
    if ((now - lqWindowMs) >= 1000) {
        lqWindowMs = now;
        uint16_t rx, dr;
        portENTER_CRITICAL(&dataMux);
        rx = windowRx; dr = windowDrop;
        windowRx = 0;  windowDrop = 0;
        portEXIT_CRITICAL(&dataMux);
        uint32_t total = (uint32_t)rx + dr;
        linkQuality = total ? (uint8_t)((rx * 100UL) / total) : 0;
    }

    // ── Send telemetry to TX every 500ms ─────────────────────────────────────
    if (now - lastTelemMs >= 500) {
        lastTelemMs = now;
        sendTelemetry(ch[6]);
    }

    // ── Serial debug every 2s ─────────────────────────────────────────────────
    if (now - lastPrintMs > 2000) {
        lastPrintMs = now;
        const char* names[] = {"NORMAL","PAIRING","FAILSAFE"};
        Serial.printf("[RX] %s  LQ:%d%%  RSSI:%ddBm  CH3:%d  ARM:%s  Drop:%u\n",
            names[(uint8_t)st], linkQuality, (int)lastRssi,
            ch[2], ch[6] > 1700 ? "ON" : "OFF", (unsigned)droppedPkts);
    }

    // ── Total-silence recovery (ESP-NOW stack glitch detection) ──────────────
    // Only armed once we have heard something since boot: a TX that is simply switched
    // off must not cause a stack restart every 30s. Servos are at failsafe meanwhile.
    // Signed compare: a packet can arrive after `now` was read, and unsigned math would call that 49 days of silence.
    if (everReceived && (int32_t)(now - lastAnyRecvMs) > 30000 && (now - silenceCheckMs) > 30000) {
        silenceCheckMs = now;
        Serial.println("[RX] WARNING: no ESP-NOW traffic for 30s — reinitializing stack");
        esp_now_deinit();
        delay(100);
        if (espnowStart()) {
            lastAnyRecvMs = now;
            Serial.println("[RX] ESP-NOW stack reinitialized");
        } else {
            Serial.println("[RX] ESP-NOW reinit failed — rebooting");
            ESP.restart();
        }
    }

    esp_task_wdt_reset(); // feed the watchdog every loop iteration
    delay(1);             // lets the idle task run / saves power; servo timing is 20ms so 1ms is fine
}
