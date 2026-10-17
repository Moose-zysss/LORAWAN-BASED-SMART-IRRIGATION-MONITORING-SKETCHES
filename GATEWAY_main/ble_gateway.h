/**
 * @file    ble_gateway.h
 * @brief   Local BLE (GATT) interface for the Irrigauge gateway.
 *
 * Header-only module, #included by GATEWAY_V4TEST.ino immediately BEFORE the
 * "REMOTE CONFIG" section. It must stay there: it uses statics that are
 * defined earlier in the sketch (lastPacket, cfg* state, hist* queue, ...).
 *
 * LIBRARY: NimBLE-Arduino 2.x (h2zero). The 1.4.x API is NOT compatible.
 *
 * DESIGN RULES
 *  - BLE callbacks run in the NimBLE host task. They only validate bytes and
 *    copy them into a single-slot queue (critical section). They never touch
 *    SD, Firestore, LoRa, prefs or the sensor state.
 *  - Everything slow (SD history read, config apply, Firestore write-back,
 *    notifications) runs from bleService(), called once per loop() turn.
 *  - Live data comes from bleOnPacket(), called by handlePacket() with the
 *    RAW LoRa packet. No second LoRa path, no change to LoRaPayload.
 *  - Settings go through the existing pipeline: cfgRev/cfgThreshold/
 *    cfgDurationS -> configOnUplink() -> sendConfigPacket() -> pump-node ack.
 *
 * ---------------------------------------------------------------------------
 *  PROTOCOL v1  (all multi-byte integers little-endian)
 * ---------------------------------------------------------------------------
 *  Service  BLE_SERVICE_UUID, advertised with the generic name "Irrigauge" (no device ID).
 *
 *  DEVINFO   READ                       JSON {"v":1,"id","fw","stale":30}
 *  LIVE      READ | NOTIFY              17 bytes
 *      0 u8  protocol version (1)
 *      1 u8  flags: bit0 = fresh (a LoRa packet arrived within SENSOR_TIMEOUT_MS)
 *                   bit1 = a packet has been received since gateway boot
 *      2..4  u8  moisture 1..3, 0xFF = sensor not reporting / invalid
 *      5 u8  humidity %, 0xFF = invalid
 *      6 u8  raw pump_flags (bits0-2 pumps, bits3-6 config revision the pump
 *            node last applied)
 *      7..8  u16 seconds since the last LoRa packet (0xFFFF = never)
 *      9..14 u16 seq1..seq3
 *      15 i8 RSSI dBm, 16 i8 SNR dB
 *  STATUS    READ                       JSON {"v","link","fb","ntp","sd","hq","hd","up","heap"}
 *  SETTINGS  READ                       JSON {"v","known","rev","thr","dur","ack","tries"}
 *  COMMAND   WRITE (with resp.)         7 bytes
 *      0 ver(1) 1 op(1 = set thr/dur) 2 reqId(1..255) 3 thr(0..100)
 *      4..5 u16 durationS(1..CONFIG_MAX_DURATION_S) 6 xor: 0x5A ^ bytes0..5
 *  RESULT    READ | NOTIFY              8 bytes
 *      0 ver, 1 reqId, 2 stage, 3 detail, 4 rev, 5 thr, 6..7 u16 durationS
 *      stage: 0 received 1 rejected 2 accepted 3 sent-to-pump(detail=try#)
 *             4 pump-acked 5 timed-out/failed
 *      detail for stage 1: 1 bad length 2 bad version 3 bad op 4 out of range
 *                          5 busy 6 bad checksum
 *  HISTREQ   WRITE (with resp.)         5 bytes: ver, reqId, u16 offset, u8 count(1..10)
 *  HISTDATA  NOTIFY                     page: ver, reqId, page#, nRec, 0, nRec * 7
 *            record: u32 windowStart(UTC s), u8 avgMoisture, u8 avgHumidity
 *            (0xFF = none), u8 pumpFlags(0-7). Window end = start + 600 s.
 *            Final summary page: ver, reqId, 0xFF, 0, 1, u16 total, u16 next.
 *
 *  NOTE: no pairing / passkey. Any BLE central in range can read and write.
 *
 *  History is READ-ONLY here: it exposes records that are still waiting in the
 *  upload queue. Nothing is removed, advanced, or re-uploaded because of BLE.
 */
#pragma once

#include <NimBLEDevice.h>

#define BLE_SERVICE_UUID   "7a3b0001-5d1e-4f2a-9c4b-8e6d2a1f0001"
#define BLE_CHR_DEVINFO    "7a3b0002-5d1e-4f2a-9c4b-8e6d2a1f0001"
#define BLE_CHR_LIVE       "7a3b0003-5d1e-4f2a-9c4b-8e6d2a1f0001"
#define BLE_CHR_STATUS     "7a3b0004-5d1e-4f2a-9c4b-8e6d2a1f0001"
#define BLE_CHR_SETTINGS   "7a3b0005-5d1e-4f2a-9c4b-8e6d2a1f0001"
#define BLE_CHR_COMMAND    "7a3b0006-5d1e-4f2a-9c4b-8e6d2a1f0001"
#define BLE_CHR_RESULT     "7a3b0007-5d1e-4f2a-9c4b-8e6d2a1f0001"
#define BLE_CHR_HISTREQ    "7a3b0008-5d1e-4f2a-9c4b-8e6d2a1f0001"
#define BLE_CHR_HISTDATA   "7a3b0009-5d1e-4f2a-9c4b-8e6d2a1f0001"

#define BLE_PROTO_VERSION      1
#define BLE_LIVE_LEN           17
#define BLE_LIVE_MIN_GAP_MS    1000UL    // max one live notification per second
#define BLE_KEEPALIVE_MS       10000UL   // lets the phone detect a silent gateway
#define BLE_STATUS_MS          5000UL
#define BLE_CMD_TIMEOUT_MS     300000UL  // 5 min without pump-node ack -> failed
#define BLE_HIST_MAX_REQ       10
#define BLE_HIST_REC_PER_PAGE  2         // 5 + 2*7 = 19 bytes: fits the default 23-byte MTU
#define BLE_HIST_NOTIFY_GAP_MS 30UL
#define BLE_WB_RETRY_MS        4000UL
#define BLE_WB_MAX_FAILS       5

// ----------------------------------------------------------------------------
// State
// ----------------------------------------------------------------------------
struct BleLiveRaw {
    bool     have;
    uint8_t  m[3];
    uint8_t  hum;
    uint8_t  pf;
    uint16_t seq[3];
    int8_t   rssi;
    int8_t   snr;
    uint32_t at;
};
static BleLiveRaw bleRaw = {};
static bool       bleLiveDirty = false;

struct BleCmdSlot {
    bool     pending;
    uint8_t  reqId;
    uint8_t  thr;
    uint16_t dur;
    uint8_t  err;       // 0 = well-formed
};
struct BleHistSlot {
    bool     pending;
    uint8_t  reqId;
    uint16_t offset;
    uint8_t  count;
    uint8_t  err;
};

static NimBLEServer         *bleServer = nullptr;
static NimBLECharacteristic *chDev = nullptr, *chLive = nullptr, *chStatus = nullptr,
                            *chSet = nullptr, *chCmd = nullptr, *chRes = nullptr,
                            *chHReq = nullptr, *chHData = nullptr;

static bool              bleReady = false;
static volatile bool     bleConnected = false;
static portMUX_TYPE      bleMux = portMUX_INITIALIZER_UNLOCKED;
static BleCmdSlot        bleCmdQ = {};
static BleHistSlot       bleHistQ = {};
static volatile bool     bleBusyCmdFlag = false;
static volatile uint8_t  bleBusyCmdReq = 0;

// config command tracking (main loop only)
static struct {
    bool     active;
    uint8_t  reqId;
    uint8_t  rev;
    uint8_t  lastTries;
    uint32_t startedAt;
} bleTrack = {};

// write-back of BLE-applied settings to Firestore thresholds/<device>
static bool     cfgWritebackPending = false;
static uint8_t  bleWbFails = 0;
static uint32_t bleWbLastTry = 0;

// history output
static uint8_t  bleHPages[BLE_HIST_MAX_REQ / BLE_HIST_REC_PER_PAGE + 1][20];
static uint8_t  bleHLens[BLE_HIST_MAX_REQ / BLE_HIST_REC_PER_PAGE + 1];
static uint8_t  bleHPageCnt = 0, bleHNext = 0, bleHFail = 0;
static bool     bleHActive = false;
static uint32_t bleHLastTx = 0;

static uint32_t bleLastLiveNotify = 0, bleLastStatus = 0;
static bool     bleLastFresh = false;
static String   bleLastSettingsJson;

// ----------------------------------------------------------------------------
// Packet hook (called from handlePacket(), main loop context)
// ----------------------------------------------------------------------------
void bleOnPacket(const LoRaPayload &p, float rssi, float snr) {
    bleRaw.m[0] = (p.sensor1_moisture <= 100) ? p.sensor1_moisture : 0xFF;
    bleRaw.m[1] = (p.sensor2_moisture <= 100) ? p.sensor2_moisture : 0xFF;
    bleRaw.m[2] = (p.sensor3_moisture <= 100) ? p.sensor3_moisture : 0xFF;
    bleRaw.hum  = (p.humidity <= 100) ? p.humidity : 0xFF;
    bleRaw.pf   = p.pump_flags;
    bleRaw.seq[0] = p.sensor1_seq;
    bleRaw.seq[1] = p.sensor2_seq;
    bleRaw.seq[2] = p.sensor3_seq;
    bleRaw.rssi = (int8_t)constrain((int)lroundf(rssi), -128, 127);
    bleRaw.snr  = (int8_t)constrain((int)lroundf(snr), -128, 127);
    bleRaw.at   = millis();
    bleRaw.have = true;
    bleLiveDirty = true;
}

// ----------------------------------------------------------------------------
// Helpers
// ----------------------------------------------------------------------------
static bool bleLinkOk() { return bleReady && bleConnected; }

static bool bleIsFresh() {
    return bleRaw.have && (millis() - bleRaw.at <= SENSOR_TIMEOUT_MS);
}

static size_t bleBuildLive(uint8_t *o) {
    const uint32_t ageS = bleRaw.have ? (millis() - bleRaw.at) / 1000UL : 0xFFFFUL;
    const uint16_t age = (ageS > 0xFFFFUL) ? 0xFFFF : (uint16_t)ageS;
    o[0] = BLE_PROTO_VERSION;
    o[1] = (bleIsFresh() ? 1 : 0) | (bleRaw.have ? 2 : 0);
    for (int i = 0; i < 3; i++) o[2 + i] = bleRaw.have ? bleRaw.m[i] : 0xFF;
    o[5] = bleRaw.have ? bleRaw.hum : 0xFF;
    o[6] = bleRaw.have ? bleRaw.pf : 0;
    o[7] = age & 0xFF;
    o[8] = age >> 8;
    for (int i = 0; i < 3; i++) {
        o[9 + 2 * i]  = bleRaw.seq[i] & 0xFF;
        o[10 + 2 * i] = bleRaw.seq[i] >> 8;
    }
    o[15] = (uint8_t)bleRaw.rssi;
    o[16] = (uint8_t)bleRaw.snr;
    return BLE_LIVE_LEN;
}

static void bleSendResult(uint8_t reqId, uint8_t stage, uint8_t detail) {
    if (!bleReady) return;
    uint8_t b[8] = {
        BLE_PROTO_VERSION, reqId, stage, detail, cfgRev, cfgThreshold,
        (uint8_t)(cfgDurationS & 0xFF), (uint8_t)(cfgDurationS >> 8)
    };
    chRes->setValue(b, sizeof(b));
    if (bleLinkOk()) chRes->notify();
    Serial.printf("[BLE] result req=%u stage=%u detail=%u rev=%u\n",
                  reqId, stage, detail, cfgRev);
}

static void bleRefreshSettings(bool force) {
    JsonDocument d;
    d["v"] = BLE_PROTO_VERSION;
    d["known"] = cfgKnown;
    d["rev"] = cfgRev;
    d["thr"] = cfgThreshold;
    d["dur"] = cfgDurationS;
    d["ack"] = cfgAcked;
    d["tries"] = cfgTries;
    String s;
    serializeJson(d, s);
    if (!force && s == bleLastSettingsJson) return;
    bleLastSettingsJson = s;
    chSet->setValue((const uint8_t *)s.c_str(), s.length());
}

static void bleRefreshStatus() {
    JsonDocument d;
    d["v"] = BLE_PROTO_VERSION;
    d["link"] = activeUplink();
    d["fb"] = (firebaseStarted && app.ready());
    d["ntp"] = ntpSynced;
    d["sd"] = sdReady;
    d["hq"] = (uint32_t)histQueued;
    d["hd"] = (uint32_t)histDropped;
    d["up"] = (uint32_t)(millis() / 1000UL);
    d["heap"] = (uint32_t)ESP.getFreeHeap();
    String s;
    serializeJson(d, s);
    chStatus->setValue((const uint8_t *)s.c_str(), s.length());
}

// ----------------------------------------------------------------------------
// BLE callbacks (NimBLE task: validate + enqueue ONLY)
// ----------------------------------------------------------------------------
class BleSrvCb : public NimBLEServerCallbacks {
public:
    void onConnect(NimBLEServer *srv, NimBLEConnInfo &ci) override {
        if (srv->getConnectedCount() > 1) {          // single local client only
            srv->disconnect(ci.getConnHandle());
            Serial.println("[BLE] second client refused");
            return;
        }
        bleConnected = true;
        Serial.println("[BLE] client connected");
    }
    void onDisconnect(NimBLEServer *srv, NimBLEConnInfo &ci, int reason) override {
        if (srv->getConnectedCount() == 0) {
            bleConnected = false;
        }
        Serial.printf("[BLE] client disconnected (reason=%d)\n", reason);
    }
};

static void bleHandleCmdWrite(const uint8_t *d, size_t n) {
    BleCmdSlot s = {};
    s.pending = true;
    s.reqId = (n >= 3) ? d[2] : 0;
    if (n != 7) s.err = 1;
    else if (d[0] != BLE_PROTO_VERSION) s.err = 2;
    else if (d[1] != 1) s.err = 3;
    else {
        uint8_t x = 0x5A;
        for (int i = 0; i < 6; i++) x ^= d[i];
        if (x != d[6]) s.err = 6;
        s.thr = d[3];
        s.dur = (uint16_t)d[4] | ((uint16_t)d[5] << 8);
    }
    portENTER_CRITICAL(&bleMux);
    if (bleCmdQ.pending) { bleBusyCmdReq = s.reqId; bleBusyCmdFlag = true; }
    else bleCmdQ = s;
    portEXIT_CRITICAL(&bleMux);
}

static void bleHandleHistWrite(const uint8_t *d, size_t n) {
    BleHistSlot s = {};
    s.pending = true;
    s.reqId = (n >= 2) ? d[1] : 0;
    if (n != 5) s.err = 1;
    else if (d[0] != BLE_PROTO_VERSION) s.err = 2;
    else {
        s.offset = (uint16_t)d[2] | ((uint16_t)d[3] << 8);
        s.count = d[4];
        if (s.count < 1 || s.count > BLE_HIST_MAX_REQ) s.err = 4;
    }
    portENTER_CRITICAL(&bleMux);
    if (!bleHistQ.pending) bleHistQ = s;      // busy: drop; the app retries on timeout
    portEXIT_CRITICAL(&bleMux);
}

class BleChrCb : public NimBLECharacteristicCallbacks {
public:
    void onWrite(NimBLECharacteristic *c, NimBLEConnInfo &ci) override {
        NimBLEAttValue v = c->getValue();
        if (c == chCmd) bleHandleCmdWrite(v.data(), v.length());
        else if (c == chHReq) bleHandleHistWrite(v.data(), v.length());
    }
};

static BleSrvCb bleSrvCb;
static BleChrCb bleChrCb;

// ----------------------------------------------------------------------------
// Init (once, from setup())
// ----------------------------------------------------------------------------
void bleBegin() {
    const uint32_t heap0 = ESP.getFreeHeap();
    const String name = "Irrigauge";   // generic: the device ID is NOT part of the advertised/GAP name

    if (!NimBLEDevice::init(name.c_str())) {
        Serial.println("[BLE] init FAILED - BLE disabled, gateway continues without it");
        return;
    }

    NimBLEDevice::setMTU(247);

    bleServer = NimBLEDevice::createServer();
    bleServer->setCallbacks(&bleSrvCb);
    bleServer->advertiseOnDisconnect(true);

    NimBLEService *svc = bleServer->createService(BLE_SERVICE_UUID);

    chDev = svc->createCharacteristic(BLE_CHR_DEVINFO, NIMBLE_PROPERTY::READ);
    chLive = svc->createCharacteristic(BLE_CHR_LIVE,
        NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
    chStatus = svc->createCharacteristic(BLE_CHR_STATUS,
        NIMBLE_PROPERTY::READ);
    chSet = svc->createCharacteristic(BLE_CHR_SETTINGS,
        NIMBLE_PROPERTY::READ);
    chCmd = svc->createCharacteristic(BLE_CHR_COMMAND,
        NIMBLE_PROPERTY::WRITE);
    chRes = svc->createCharacteristic(BLE_CHR_RESULT,
        NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
    chHReq = svc->createCharacteristic(BLE_CHR_HISTREQ,
        NIMBLE_PROPERTY::WRITE);
    chHData = svc->createCharacteristic(BLE_CHR_HISTDATA, NIMBLE_PROPERTY::NOTIFY);

    chCmd->setCallbacks(&bleChrCb);
    chHReq->setCallbacks(&bleChrCb);

    // Static, non-secret identity data.
    {
        JsonDocument d;
        d["v"] = BLE_PROTO_VERSION;
        d["id"] = GATEWAY_DEVICE_ID;
        d["fw"] = FW_VERSION;
        d["stale"] = (uint32_t)(SENSOR_TIMEOUT_MS / 1000UL);
        String s;
        serializeJson(d, s);
        chDev->setValue((const uint8_t *)s.c_str(), s.length());
    }
    uint8_t live[BLE_LIVE_LEN];
    chLive->setValue(live, bleBuildLive(live));
    bleRefreshSettings(true);
    bleRefreshStatus();
    { uint8_t z[8] = {BLE_PROTO_VERSION, 0, 0, 0, 0, 0, 0, 0}; chRes->setValue(z, sizeof(z)); }  // reads never return empty

    bleServer->start();

    NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
    adv->addServiceUUID(BLE_SERVICE_UUID);
    NimBLEAdvertisementData sr;
    sr.setName(name.c_str());
    adv->setScanResponseData(sr);
    adv->start();

    bleReady = true;
    Serial.printf("[BLE] advertising as \"%s\"  heap %u -> %u (used %u)\n",
                  name.c_str(), (unsigned)heap0, (unsigned)ESP.getFreeHeap(),
                  (unsigned)(heap0 - ESP.getFreeHeap()));
}

// ----------------------------------------------------------------------------
// History read (main loop only; read-only on the queue)
// ----------------------------------------------------------------------------
struct BleHRec { uint32_t w; uint8_t m, h, pf; };

static bool bleHistParse(const String &line, BleHRec &r) {
    JsonDocument d;
    if (deserializeJson(d, line)) return false;
    if (d["w"].isNull() || d["m"].isNull()) return false;
    r.w = d["w"].as<uint32_t>();
    r.m = (uint8_t)constrain(d["m"].as<int>(), 0, 100);
    r.h = d["h"].isNull() ? 0xFF : (uint8_t)constrain(d["h"].as<int>(), 0, 100);
    r.pf = (uint8_t)(((int)(d["pf"] | 0)) & 0x07);
    return true;
}

// Reads up to `count` valid records starting at queue line `offset`.
// `next` = offset + number of queue lines consumed (corrupt lines count).
static void bleHistLoad(uint16_t offset, uint8_t count, BleHRec *out, uint8_t &n, uint16_t &next) {
    n = 0;
    next = offset;
    if (!sdReady) {
        uint16_t idx = offset;
        while (n < count && idx < histRamCount) {
            String l = String(histRam[(histRamHead + idx) % HISTORY_RAM_SLOTS]);
            BleHRec r;
            if (bleHistParse(l, r)) out[n++] = r;
            idx++;
        }
        next = idx;
        return;
    }
    if (!SD.exists(HIST_FILE)) return;
    File f = SD.open(HIST_FILE, FILE_READ);
    if (!f) return;
    if (f.seek(histHead)) {
        uint16_t idx = 0;
        while (f.available() && n < count) {
            String l = f.readStringUntil('\n');
            l.trim();
            if (!l.length()) continue;
            if (idx >= offset) {
                BleHRec r;
                if (bleHistParse(l, r)) out[n++] = r;
                next = idx + 1;
            }
            idx++;
        }
    }
    f.close();
}

static void bleProcessHist(const BleHistSlot &r) {
    if (r.err) {
        Serial.printf("[BLE] history request rejected (err=%u)\n", r.err);
        return;   // the app times out and retries; no partial output
    }
    BleHRec recs[BLE_HIST_MAX_REQ];
    uint8_t n = 0;
    uint16_t next = r.offset;
    bleHistLoad(r.offset, r.count, recs, n, next);

    bleHPageCnt = 0;
    uint8_t i = 0, pg = 0;
    while (i < n) {
        const uint8_t k = min((uint8_t)BLE_HIST_REC_PER_PAGE, (uint8_t)(n - i));
        uint8_t *p = bleHPages[bleHPageCnt];
        p[0] = BLE_PROTO_VERSION; p[1] = r.reqId; p[2] = pg; p[3] = k; p[4] = 0;
        size_t o = 5;
        for (uint8_t j = 0; j < k; j++, i++) {
            const BleHRec &x = recs[i];
            p[o++] = x.w & 0xFF; p[o++] = (x.w >> 8) & 0xFF;
            p[o++] = (x.w >> 16) & 0xFF; p[o++] = (x.w >> 24) & 0xFF;
            p[o++] = x.m; p[o++] = x.h; p[o++] = x.pf;
        }
        bleHLens[bleHPageCnt++] = (uint8_t)o;
        pg++;
    }
    uint8_t *s = bleHPages[bleHPageCnt];
    const uint16_t total = (uint16_t)min((uint32_t)histQueued, (uint32_t)0xFFFF);
    s[0] = BLE_PROTO_VERSION; s[1] = r.reqId; s[2] = 0xFF; s[3] = 0; s[4] = 1;
    s[5] = total & 0xFF; s[6] = total >> 8; s[7] = next & 0xFF; s[8] = next >> 8;
    bleHLens[bleHPageCnt++] = 9;
    bleHNext = 0;
    bleHFail = 0;
    bleHActive = true;
    Serial.printf("[BLE] history req=%u offset=%u -> %u record(s), total=%u next=%u\n",
                  r.reqId, r.offset, n, total, next);
}

// ----------------------------------------------------------------------------
// Settings command (main loop)
// ----------------------------------------------------------------------------
static void bleProcessCmd(const BleCmdSlot &c) {
    bleSendResult(c.reqId, 0, 0);                              // received
    if (c.err) { bleSendResult(c.reqId, 1, c.err); return; }   // rejected
    if (c.thr > 100 || c.dur < 1 || c.dur > CONFIG_MAX_DURATION_S) {
        bleSendResult(c.reqId, 1, 4);
        return;
    }

    const bool changed = !(cfgKnown && cfgThreshold == c.thr && cfgDurationS == c.dur);
    if (changed) {
        // Same bookkeeping as the end of tryPollConfig(): new revision, un-ack,
        // persist. configOnUplink()/sendConfigPacket() then deliver it over LoRa
        // on the next pump-node uplink and wait for the revision echo.
        cfgThreshold = c.thr;
        cfgDurationS = c.dur;
        cfgRev = (cfgRev % 15) + 1;
        cfgKnown = true;
        cfgAcked = false;
        cfgTries = 0;
        cfgLastTx = 0;
        prefs.putUChar("crev", cfgRev);
        prefs.putUChar("cthr", cfgThreshold);
        prefs.putUShort("cdur", cfgDurationS);
        cfgWritebackPending = true;      // keep Firestore thresholds/<id> in step
        bleWbFails = 0;
        lastCfgPoll = millis();          // postpone the next Firestore poll
        Serial.printf("[CFG] BLE config rev=%u thr=%u%% dur=%us - will send on next uplink\n",
                      cfgRev, cfgThreshold, cfgDurationS);
    }

    bleTrack.active = true;
    bleTrack.reqId = c.reqId;
    bleTrack.rev = cfgRev;
    bleTrack.lastTries = cfgTries;
    bleTrack.startedAt = millis();
    bleSendResult(c.reqId, 2, 0);                               // accepted by the gateway

    if (!changed && cfgAcked) {                                  // already on the pump node
        bleSendResult(c.reqId, 4, 0);
        bleTrack.active = false;
    }
}

static void bleTrackProgress() {
    if (!bleTrack.active) return;
    if (cfgAcked && cfgRev == bleTrack.rev) {
        bleSendResult(bleTrack.reqId, 4, 0);                    // pump node echoed the revision
        bleTrack.active = false;
        return;
    }
    if (cfgRev != bleTrack.rev) {                                // superseded (e.g. Firestore change)
        bleSendResult(bleTrack.reqId, 5, 2);
        bleTrack.active = false;
        return;
    }
    if (cfgTries != bleTrack.lastTries && cfgTries > 0) {
        bleTrack.lastTries = cfgTries;
        bleSendResult(bleTrack.reqId, 3, cfgTries);              // LoRa config packet transmitted
    }
    if ((cfgTries >= CFG_MAX_TRIES && !cfgAcked) ||
        (millis() - bleTrack.startedAt > BLE_CMD_TIMEOUT_MS)) {
        bleSendResult(bleTrack.reqId, 5, 1);                     // no acknowledgement
        bleTrack.active = false;
    }
}

// PATCH thresholds/<device> {thresholdPercentage, duration} after a BLE change so
// the 30 s Firestore poll does not revert it. Blocking HTTPS, same pattern as
// tryFlushHistory(); only runs when online and a client is connected.

static void bleWriteback() {
    if (!cfgWritebackPending) return;
    if (firestoreBusy || !isOnline() || !firebaseStarted || !app.ready()) return;
    if (firestoreCooldownUntil != 0 && (int32_t)(firestoreCooldownUntil - millis()) > 0) return;
    if (millis() - bleWbLastTry < BLE_WB_RETRY_MS) return;
    bleWbLastTry = millis();

    String body;
    {
        JsonDocument bj;
        JsonObject f = bj["fields"].to<JsonObject>();
        f["thresholdPercentage"]["integerValue"] = String((int)cfgThreshold);
        f["duration"]["integerValue"] = String((int)(cfgDurationS / CONFIG_DURATION_UNIT_S));
        serializeJson(bj, body);
    }
    const String docPath = String(CONFIG_COLLECTION) + "/" + GATEWAY_DEVICE_ID;

    resetFirestoreTransport();
    firestoreBusy = true;
    String resp;
    int code = 0;
    const bool ok = rawFirestorePatch(docPath, "thresholdPercentage,duration", body, resp, code);
    firestoreBusy = false;
    firestoreTransportResetPending = true;
    firestoreCooldownUntil = millis() + FIRESTORE_TLS_COOLDOWN_MS;

    if (ok && code == 200) {
        cfgWritebackPending = false;
        lastCfgPoll = millis();
        Serial.println("[CFG] BLE settings written back to Firestore");
        return;
    }
    bleWbFails++;
    Serial.printf("[CFG] write-back failed http=%d (%u/%u)\n", code, bleWbFails, BLE_WB_MAX_FAILS);
    if (isPermanentHttpError(code) || bleWbFails >= BLE_WB_MAX_FAILS) {
        cfgWritebackPending = false;     // give up; the next poll will follow the Firestore document
        Serial.println("[CFG] write-back abandoned - Firestore document may override BLE settings");
    } else if (code == 0) {
        noteUplinkFailure();
    }
}

// ----------------------------------------------------------------------------
// Main-loop service (non-blocking apart from the bounded SD read / HTTPS
// write-back described above)
// ----------------------------------------------------------------------------
void bleService() {
    if (!bleReady) return;
    const uint32_t now = millis();

    // 1. incoming requests handed over by the NimBLE task
    BleCmdSlot cmd = {};
    BleHistSlot hr = {};
    bool busyFlag = false;
    uint8_t busyReq = 0;
    portENTER_CRITICAL(&bleMux);
    if (bleCmdQ.pending) { cmd = bleCmdQ; bleCmdQ.pending = false; }
    if (bleHistQ.pending) { hr = bleHistQ; bleHistQ.pending = false; }
    if (bleBusyCmdFlag) { busyFlag = true; busyReq = bleBusyCmdReq; bleBusyCmdFlag = false; }
    portEXIT_CRITICAL(&bleMux);

    if (busyFlag) bleSendResult(busyReq, 1, 5);
    if (cmd.pending) bleProcessCmd(cmd);
    if (hr.pending && !bleHActive) bleProcessHist(hr);

    // 2. command progress + settings characteristic
    bleTrackProgress();
    bleRefreshSettings(false);

    // 3. live data: event-driven, max 1/s, plus a 10 s keep-alive
    {
        const bool freshNow = bleIsFresh();
        const bool gapOk = (now - bleLastLiveNotify) >= BLE_LIVE_MIN_GAP_MS;
        const bool due = (gapOk && (bleLiveDirty || freshNow != bleLastFresh)) ||
                         ((now - bleLastLiveNotify) >= BLE_KEEPALIVE_MS);
        if (due) {
            uint8_t buf[BLE_LIVE_LEN];
            chLive->setValue(buf, bleBuildLive(buf));
            if (bleLinkOk()) chLive->notify();
            bleLiveDirty = false;
            bleLastFresh = freshNow;
            bleLastLiveNotify = now;
        }
    }

    // 4. status (read-only, refreshed so reads are current)
    if (now - bleLastStatus >= BLE_STATUS_MS) {
        bleLastStatus = now;
        bleRefreshStatus();
    }

    // 5. paced history notifications
    if (bleHActive && (now - bleHLastTx) >= BLE_HIST_NOTIFY_GAP_MS) {
        bleHLastTx = now;
        if (!bleLinkOk()) {
            bleHActive = false;
        } else {
            chHData->setValue(bleHPages[bleHNext], bleHLens[bleHNext]);
            if (chHData->notify()) {
                if (++bleHNext >= bleHPageCnt) bleHActive = false;
            } else if (++bleHFail > 100) {
                bleHActive = false;
                Serial.println("[BLE] history notify failing - aborted");
            }
        }
    }

    // 6. Firestore write-back of BLE-applied settings
    bleWriteback();
}