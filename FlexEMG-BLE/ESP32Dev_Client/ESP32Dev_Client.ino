/*
  S3_BLE_Binary_Client.ino  —  runs on the ESP32-S3 (the hub plugged into the Mac)

  WHAT IT DOES
    1. Finds both XIAOs over BLE (by their service UUIDs) and stays connected to both.
    2. Receives their 70-byte packets (20 x 24-bit samples each, see XIAO_BLE_Sine_Server.ino).
    3. Wraps each packet in a small BINARY "frame" and sends it to the Mac over the
       serial port. emg_app.py reads those frames.
    4. Also sends TEXT frames: connection messages, debug messages, and a once-per-second
       heartbeat. If the app shows heartbeats, the serial link works, even with no XIAOs.

  SERIAL FRAME FORMAT (S3 -> Mac), every frame looks like this:
    byte 0       0xA5        sync byte 1 } marks the start of a frame
    byte 1       0x5A        sync byte 2 }
    byte 2       type        1 = samples, 2 = text message
    byte 3       N           payload length in bytes (0..255)
    bytes 4..    payload     N bytes (see below)
    last byte    checksum    (type + N + every payload byte) & 0xFF

  SAMPLES PAYLOAD (type 1), little-endian, 16 + 3*count bytes:
    uint8   module         1 or 2
    uint32  first_counter  sample number of the first value
    uint64  t0_us          time of the first value, microseconds on that XIAO's clock
    uint16  period_us      microseconds between values (500 = 2000 samples/s)
    uint8   count          number of values (20)
    uint24 x count         the 24-bit values, 3 bytes each, lowest byte first
                           (copied unchanged from the XIAO packet)

  TEXT PAYLOAD (type 2): plain ASCII, no line ending.

  SAMPLE RATE CONSISTENCY
    The S3 has no rate setting of its own. It copies period_us from each XIAO packet,
    so the rate is set only on the XIAOs (SAMPLE_RATE_HZ) and checked by the app.

  SERIAL PORT
    Output goes to UART0 at 921600 baud. That is the port the board's USB-to-serial chip
    exposes (/dev/cu.usbmodem5C834082531 on the Mac). This sketch picks UART0 whether
    or not "USB CDC On Boot" is enabled in the Tools menu.
    The Arduino Serial Monitor will show junk: the output is binary. Use emg_app.py.

  DEBUG
    Debug messages are sent as text frames and printed by the app. Every debug block is
    marked "// DEBUG" so you can delete it later.

  Uses only the Arduino BLE library (no ESP-IDF calls). ESP32 Arduino core 3.x.
*/

#include <BLEDevice.h>
#include <inttypes.h>
#include <stdarg.h>

// =====================================================================
// Which serial port to write to: always UART0 (the USB-to-serial chip).
// With "USB CDC On Boot" enabled, `Serial` would be the native USB port instead,
// and UART0 is called `Serial0`.
// =====================================================================
#if ARDUINO_USB_CDC_ON_BOOT
  #define LINK Serial0
#else
  #define LINK Serial
#endif

#define CHARACTERISTIC_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a8"

// =====================================================================
// Settings
// =====================================================================
static const uint32_t SERIAL_BAUD     = 921600;   // MUST MATCH BAUD in emg_app.py
static const uint32_t SCAN_SECONDS    = 3;        // length of each BLE scan
static const uint32_t STATUS_EVERY_MS = 1000;     // heartbeat / summary interval
static const size_t   RING_BYTES      = 16384;    // serial output buffer (~1 s of data)

// Frame constants (must match emg_app.py)
static const uint8_t SYNC1 = 0xA5;
static const uint8_t SYNC2 = 0x5A;
static const uint8_t FRAME_SAMPLES = 1;
static const uint8_t FRAME_TEXT    = 2;

// XIAO packet layout (must match XIAO_BLE_Sine_Server.ino)
static const size_t XIAO_HEADER_BYTES = 10;   // counter(4) + time(4) + period(2)
static const size_t BYTES_PER_SAMPLE  = 3;    // uint24
static const size_t MAX_SAMPLES_PER_PACKET = (255 - 16) / BYTES_PER_SAMPLE;   // what fits in one frame (79)
static const uint16_t MIN_MTU = 3 + 10 + 20 * 3;   // 73: smallest MTU that carries a 70-byte packet

// =====================================================================
// One entry per XIAO
// =====================================================================
struct Peer {
  const char* label;                     // name used in messages
  uint8_t module;                        // module number sent to the app (1 or 2)
  BLEUUID serviceUUID;                   // what this XIAO advertises
  BLEClient* client = nullptr;           // BLE connection object (reused on reconnect)
  BLEAdvertisedDevice* device = nullptr; // what the scan found (address etc.)
  BLERemoteCharacteristic* chr = nullptr;// the data characteristic, once connected
  volatile bool doConnect = false;       // scan found it; loop() should connect
  volatile bool connected = false;
  bool failed = false;                   // wrong sketch on the XIAO: stop retrying

  // Stream bookkeeping (guarded by ringMux because the BLE task and loop() both touch it)
  uint32_t nextCounter = 0;    // counter we expect in the next packet
  bool haveCounter = false;    // false until the first packet arrives
  uint32_t lastT0 = 0;         // previous packet's 32-bit time, to detect the wrap
  uint32_t clockWraps = 0;     // how many times the 32-bit microsecond clock wrapped

  // Per-second statistics for the heartbeat (also guarded by ringMux)
  uint32_t packets = 0, samples = 0, lost = 0, badPackets = 0;
  uint32_t lastValue = 0;   // last 24-bit sample (DEBUG / heartbeat)
  bool loggedFirstPacket = false;        // DEBUG: describe the first packet once

  Peer(const char* l, uint8_t m, const char* uuid) : label(l), module(m), serviceUUID(uuid) {}
};

static Peer peers[] = {
  Peer("XIAO 1", 1, "4fafc201-1fb5-459e-8fcc-c5c9c331914b"),
  Peer("XIAO 2", 2, "42bd297e-159e-4f59-8072-caaaec745f78"),
};
static const int NUM_PEERS = sizeof(peers) / sizeof(peers[0]);

static BLEUUID charUUID(CHARACTERISTIC_UUID);
static volatile bool scanning = false;
static uint32_t lastStatus = 0;

// =====================================================================
// Output ring buffer.
// Everything bound for the serial port goes in here as complete frames, and only loop()
// writes to the port. That way frames from the BLE task and from loop() never get
// mixed together mid-frame.
// =====================================================================
static uint8_t ring[RING_BYTES];
static size_t ringHead = 0, ringTail = 0;   // write position, read position
static uint32_t droppedFrames = 0;          // frames lost because the buffer was full
static portMUX_TYPE ringMux = portMUX_INITIALIZER_UNLOCKED;

// Free space in the ring (one byte is kept empty to tell "full" from "empty").
static size_t ringFreeLocked() {
  return (ringTail + RING_BYTES - ringHead - 1) % RING_BYTES;
}

static void ringPutLocked(uint8_t b) {
  ring[ringHead] = b;
  ringHead = (ringHead + 1) % RING_BYTES;
}

// Build one frame and add it to the ring: all of it, or none of it if there's no room.
// Must be called with ringMux held.
static void pushFrameLocked(uint8_t type, const uint8_t* payload, uint8_t len) {
  if ((size_t)len + 5 > ringFreeLocked()) {
    droppedFrames++;
    return;
  }
  uint8_t sum = type + len;
  ringPutLocked(SYNC1);
  ringPutLocked(SYNC2);
  ringPutLocked(type);
  ringPutLocked(len);
  for (uint8_t i = 0; i < len; i++) {
    ringPutLocked(payload[i]);
    sum += payload[i];
  }
  ringPutLocked(sum);   // checksum: lets the app reject frames damaged in transit
}

static void pushFrame(uint8_t type, const uint8_t* payload, uint8_t len) {
  portENTER_CRITICAL(&ringMux);
  pushFrameLocked(type, payload, len);
  portEXIT_CRITICAL(&ringMux);
}

// printf-style text message to the app (shown in its terminal and plot title).
static void sendText(const char* fmt, ...) {
  char buf[200];
  va_list args;
  va_start(args, fmt);
  int n = vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  if (n < 0) return;
  if (n > (int)sizeof(buf) - 1) n = sizeof(buf) - 1;
  pushFrame(FRAME_TEXT, (const uint8_t*)buf, (uint8_t)n);
}

// Called from loop(): move bytes from the ring to the serial port.
static void drainToSerial() {
  static uint8_t chunk[1024];
  for (int rounds = 0; rounds < 32; rounds++) {   // capped so loop() keeps running
    size_t n = 0;
    portENTER_CRITICAL(&ringMux);
    while (n < sizeof(chunk) && ringTail != ringHead) {
      chunk[n++] = ring[ringTail];
      ringTail = (ringTail + 1) % RING_BYTES;
    }
    portEXIT_CRITICAL(&ringMux);
    if (n == 0) return;
    LINK.write(chunk, n);   // blocks only if the UART's own buffer is full
  }
}

// Little-endian helpers for building the samples payload.
static void put16(uint8_t* p, uint16_t v) { memcpy(p, &v, 2); }
static void put32(uint8_t* p, uint32_t v) { memcpy(p, &v, 4); }
static void put64(uint8_t* p, uint64_t v) { memcpy(p, &v, 8); }

// =====================================================================
// A packet arrived from XIAO number idx (runs in the BLE task).
// =====================================================================
static void handlePacket(int idx, const uint8_t* data, size_t len) {
  Peer& p = peers[idx];

  // A valid packet is a 10-byte header plus at least one 3-byte sample.
  // A 20-byte packet here means the MTU stayed at the default and the XIAO's
  // 70-byte packets are being cut short.
  size_t count = (len >= XIAO_HEADER_BYTES) ? (len - XIAO_HEADER_BYTES) / BYTES_PER_SAMPLE : 0;
  if (len < XIAO_HEADER_BYTES + BYTES_PER_SAMPLE ||
      (len - XIAO_HEADER_BYTES) % BYTES_PER_SAMPLE != 0 ||
      count > MAX_SAMPLES_PER_PACKET) {
    portENTER_CRITICAL(&ringMux);
    p.badPackets++;
    portEXIT_CRITICAL(&ringMux);
    sendText("[DEBUG] %s sent a %u-byte packet, expected 10 + 3*n (70). Wrong sketch or MTU too small?",
             p.label, (unsigned)len);   // DEBUG
    return;
  }

  // Read the XIAO header.
  uint32_t first, t0;
  uint16_t period;
  memcpy(&first, data, 4);
  memcpy(&t0, data + 4, 4);
  memcpy(&period, data + 8, 2);

  // Build the samples payload for the app.
  uint8_t payload[16 + BYTES_PER_SAMPLE * MAX_SAMPLES_PER_PACKET];
  bool describeFirst = false;   // DEBUG

  portENTER_CRITICAL(&ringMux);
  // Detect lost packets, a rebooted XIAO, and the 32-bit clock wrap.
  if (p.haveCounter) {
    if (first < p.nextCounter) {
      p.clockWraps = 0;                       // counter went backwards: XIAO rebooted
    } else {
      if (first > p.nextCounter) p.lost += first - p.nextCounter;   // samples never arrived
      if (t0 < p.lastT0) p.clockWraps++;      // 32-bit microsecond clock rolled over
    }
  }
  p.nextCounter = first + count;
  p.haveCounter = true;
  p.lastT0 = t0;
  uint64_t t0_64 = ((uint64_t)p.clockWraps << 32) | t0;   // full 64-bit time

  payload[0] = p.module;
  put32(payload + 1, first);
  put64(payload + 5, t0_64);
  put16(payload + 13, period);
  payload[15] = (uint8_t)count;
  for (size_t i = 0; i < count; i++) {
    // Copy the 3 bytes unchanged (still lowest byte first).
    const uint8_t* src = data + XIAO_HEADER_BYTES + BYTES_PER_SAMPLE * i;
    uint8_t* dst = payload + 16 + BYTES_PER_SAMPLE * i;
    dst[0] = src[0];
    dst[1] = src[1];
    dst[2] = src[2];
    p.lastValue = src[0] | (src[1] << 8) | ((uint32_t)src[2] << 16);
  }
  pushFrameLocked(FRAME_SAMPLES, payload, (uint8_t)(16 + BYTES_PER_SAMPLE * count));

  p.packets++;
  p.samples += count;
  if (!p.loggedFirstPacket) {   // DEBUG
    p.loggedFirstPacket = true; // DEBUG
    describeFirst = true;       // DEBUG
  }                             // DEBUG
  portEXIT_CRITICAL(&ringMux);

  // DEBUG: describe the very first packet from each XIAO, so you can check the layout.
  if (describeFirst) {                                                                     // DEBUG
    const uint8_t* s0 = data + XIAO_HEADER_BYTES;                                          // DEBUG
    uint32_t w0 = s0[0] | (s0[1] << 8) | ((uint32_t)s0[2] << 16);                          // DEBUG
    sendText("[DEBUG] first packet from %s: %u bytes, counter %" PRIu32 ", time %" PRIu32
             " us, period %u us (= %u samples/s), %u values, first value %u",
             p.label, (unsigned)len, first, t0, (unsigned)period,
             period ? (unsigned)(1000000UL / period) : 0, (unsigned)count, (unsigned)w0);  // DEBUG
  }                                                                                        // DEBUG
}

// =====================================================================
// BLE callbacks
// =====================================================================

// Notification from a XIAO: work out which one by its characteristic pointer.
static void notifyCallback(BLERemoteCharacteristic* chr, uint8_t* data,
                           size_t length, bool isNotify) {
  for (int i = 0; i < NUM_PEERS; i++) {
    if (peers[i].chr == chr) {
      handlePacket(i, data, length);
      return;
    }
  }
}

// Connection lost: mark it, and loop() will start scanning again.
class ClientCallbacks : public BLEClientCallbacks {
 public:
  explicit ClientCallbacks(int idx) : idx(idx) {}
  void onConnect(BLEClient* c) override {}
  void onDisconnect(BLEClient* c) override {
    Peer& p = peers[idx];
    p.connected = false;
    p.chr = nullptr;
    sendText("%s disconnected, scanning again", p.label);
  }
 private:
  int idx;
};

// Each device the scan hears: is it one of our XIAOs that isn't connected yet?
class ScanCallbacks : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice dev) override {
    if (!dev.haveServiceUUID()) return;
    for (int i = 0; i < NUM_PEERS; i++) {
      Peer& p = peers[i];
      if (p.connected || p.doConnect || p.failed) continue;
      if (dev.isAdvertisingService(p.serviceUUID)) {
        sendText("found %s (\"%s\" @ %s)", p.label, dev.getName().c_str(),
                 dev.getAddress().toString().c_str());
        BLEDevice::getScan()->stop();   // stop scanning so we can connect
        scanning = false;
        delete p.device;                // safe if nullptr
        p.device = new BLEAdvertisedDevice(dev);
        p.doConnect = true;             // loop() does the actual connecting
        return;
      }
    }
  }
};

static void scanComplete(BLEScanResults results) {
  scanning = false;
}

// =====================================================================
// Connect to XIAO number i and subscribe to its notifications (runs in loop()).
// =====================================================================
static bool connectPeer(int i) {
  Peer& p = peers[i];
  if (p.client == nullptr) {   // create once, reuse on every reconnect
    p.client = BLEDevice::createClient();
    p.client->setClientCallbacks(new ClientCallbacks(i));
  }

  sendText("connecting to %s...", p.label);
  if (!p.client->connect(p.device)) {
    sendText("connection to %s FAILED, will retry", p.label);
    return false;
  }
  p.client->setMTU(517);   // REQUIRED: the XIAO's 70-byte packets need an MTU of at least 73
  if (p.client->getMTU() < MIN_MTU) {
    sendText("%s WARNING: MTU is only %u (need >= %u). Packets will be cut short and rejected.",
             p.label, (unsigned)p.client->getMTU(), (unsigned)MIN_MTU);
  }

  BLERemoteService* svc = p.client->getService(p.serviceUUID);
  if (svc == nullptr) {
    sendText("%s: service not found", p.label);
    p.client->disconnect();
    return false;
  }
  BLERemoteCharacteristic* c = svc->getCharacteristic(charUUID);
  if (c == nullptr) {
    sendText("%s: characteristic not found", p.label);
    p.client->disconnect();
    return false;
  }
  if (!c->canNotify()) {
    sendText("%s ERROR: no notify. Flash it with XIAO_BLE_Sine_Server.ino", p.label);
    p.failed = true;   // don't keep retrying a XIAO with the wrong sketch
    p.client->disconnect();
    return false;
  }

  p.chr = c;
  c->registerForNotify(notifyCallback);   // from now on, packets arrive in notifyCallback
  p.connected = true;
  sendText("%s connected and streaming (MTU %u)", p.label, (unsigned)p.client->getMTU());
  return true;
}

// =====================================================================
// Heartbeat: one text frame per second with everything worth knowing.
// =====================================================================
static void sendHeartbeat() {
  uint32_t now = millis();
  float secs = (now - lastStatus) / 1000.0f;
  lastStatus = now;
  if (secs <= 0) return;

  // Copy and reset the counters under the lock.
  uint32_t pk[NUM_PEERS], sa[NUM_PEERS], lo[NUM_PEERS], bad[NUM_PEERS];
  uint32_t last[NUM_PEERS];
  uint32_t drops;
  portENTER_CRITICAL(&ringMux);
  for (int i = 0; i < NUM_PEERS; i++) {
    pk[i] = peers[i].packets;
    sa[i] = peers[i].samples;
    lo[i] = peers[i].lost;
    bad[i] = peers[i].badPackets;
    last[i] = peers[i].lastValue;
    peers[i].packets = peers[i].samples = peers[i].lost = peers[i].badPackets = 0;
  }
  drops = droppedFrames;
  droppedFrames = 0;
  portEXIT_CRITICAL(&ringMux);

  char line[220];
  size_t used = snprintf(line, sizeof(line), "S3 up %lus", (unsigned long)(now / 1000));
  for (int i = 0; i < NUM_PEERS; i++) {
    const char* state = peers[i].failed ? "WRONG SKETCH"
                      : peers[i].connected ? "ok" : "searching";
    used += snprintf(line + used, sizeof(line) - used,
                     " | %s %s %.0f pkt/s %.0f samp/s lost %u last %lu",
                     peers[i].label, state, pk[i] / secs, sa[i] / secs,
                     (unsigned)lo[i], (unsigned long)last[i]);
    if (bad[i]) {                                                                 // DEBUG
      used += snprintf(line + used, sizeof(line) - used, " bad %u", (unsigned)bad[i]);   // DEBUG
    }                                                                             // DEBUG
    if (used >= sizeof(line)) break;
  }
  if (used < sizeof(line)) snprintf(line + used, sizeof(line) - used, " | serial drops %u", (unsigned)drops);
  sendText("%s", line);
}

// =====================================================================
// setup() / loop()
// =====================================================================
void setup() {
  LINK.setTxBufferSize(4096);   // must come before begin()
  LINK.begin(SERIAL_BAUD);

  sendText("S3 booted. Binary frames at %u baud.", (unsigned)SERIAL_BAUD);
#if ARDUINO_USB_CDC_ON_BOOT
  sendText("[DEBUG] USB CDC On Boot is enabled; writing to Serial0 (UART0).");   // DEBUG
#else
  sendText("[DEBUG] USB CDC On Boot is disabled; writing to Serial (UART0).");   // DEBUG
#endif

  BLEDevice::init("S3 Client");
  BLEDevice::setMTU(517);

  BLEScan* scan = BLEDevice::getScan();
  scan->setAdvertisedDeviceCallbacks(new ScanCallbacks());
  scan->setActiveScan(true);   // ask devices for their scan response too
  scan->setInterval(100);
  scan->setWindow(99);

  lastStatus = millis();
}

void loop() {
  // 1. Connect to anything the scan found.
  for (int i = 0; i < NUM_PEERS; i++) {
    if (peers[i].doConnect) {
      peers[i].doConnect = false;
      connectPeer(i);
    }
  }

  // 2. While any XIAO is missing, keep a scan running in the background.
  bool anyMissing = false;
  for (int i = 0; i < NUM_PEERS; i++) {
    if (!peers[i].connected && !peers[i].doConnect && !peers[i].failed) anyMissing = true;
  }
  if (anyMissing && !scanning) {
    scanning = true;
    BLEDevice::getScan()->clearResults();
    BLEDevice::getScan()->start(SCAN_SECONDS, scanComplete, false);   // non-blocking
  }

  // 3. Send everything waiting to the Mac.
  drainToSerial();

  // 4. Once a second: heartbeat.
  if (millis() - lastStatus >= STATUS_EVERY_MS) sendHeartbeat();

  delay(1);
}
