/*
  XIAO_BLE_Sine_Server.ino  —  runs on EACH XIAO (set BOARD_ID to 1 or 2 before uploading)

  WHAT IT DOES
    1. A hardware timer fires SAMPLE_RATE_HZ times per second.
    2. Each tick produces one 12-bit sample (right now: a 5 Hz test sine wave).
    3. Every SAMPLES_PER_NOTIFY (5) samples are packed into one 20-byte BINARY packet.
    4. Each packet is sent to the S3 as one BLE notification.
       -> 1000 samples/s  =  200 notifications/s (5 times slower than the sample rate).

  BLE PACKET FORMAT (little-endian, 20 bytes total)
    bytes 0-3   uint32  counter of the FIRST sample in this packet (+1 per sample, from boot)
    bytes 4-7   uint32  time of the FIRST sample, in microseconds on THIS XIAO's clock
                        (only the low 32 bits; the S3 handles the wrap every ~71 minutes)
    bytes 8-9   uint16  microseconds between samples (1,000,000 / SAMPLE_RATE_HZ)
    bytes 10-19 5 x uint16, one 12-bit sample each (0..4095)

  SAMPLE RATE CONSISTENCY
    SAMPLE_RATE_HZ below is the ONLY place the rate is set on the hardware side.
    The S3 does not have its own setting: it reads bytes 8-9 from every packet.
    emg_app.py has SAMPLE_RATE = 1000 and checks every packet against it.

  DEBUG OUTPUT
    This XIAO's own USB serial port (115200 baud) prints status once per second.
    Every debug block is marked "// DEBUG" so you can delete it later.

  Uses only the Arduino BLE library (no ESP-IDF calls). ESP32 Arduino core 3.x.
*/

#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLE2902.h>     // the "turn notifications on" switch the S3 flips; may warn "deprecated" (fine)
#include <esp_timer.h>   // esp_timer_get_time(): microseconds since this XIAO booted
#include <math.h>        // sin(), used once at startup to build the sine table

// =====================================================================
// Which XIAO is this?  1 or 2.  Picks the UUID and name the S3 looks for.
// =====================================================================
#define BOARD_ID 2

#if BOARD_ID == 1
  #define SERVICE_UUID "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
  #define DEVICE_NAME  "XIAO 1 Server"
#else
  #define SERVICE_UUID "42bd297e-159e-4f59-8072-caaaec745f78"
  #define DEVICE_NAME  "XIAO 2 Server"
#endif
// Same characteristic UUID on both XIAOs; the S3 tells them apart by service UUID.
#define CHARACTERISTIC_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a8"

// =====================================================================
// Stream settings
// =====================================================================
static const uint32_t SAMPLE_RATE_HZ     = 1000;  // samples per second. MUST MATCH SAMPLE_RATE in emg_app.py
static const uint16_t SAMPLES_PER_NOTIFY = 5;     // samples per BLE packet
static const size_t   QUEUE_BATCHES      = 64;    // packets buffered if BLE stalls (64 x 5 ms = 320 ms)

// Test signal: a sine wave centred in the 12-bit range.
static const uint32_t SINE_HZ        = 5;      // frequency of the test wave
static const int      SINE_CENTER    = 2048;   // middle of 0..4095
static const int      SINE_AMPLITUDE = 2000;   // peak distance from the centre (stays inside 0..4095)

// One full sine cycle = SAMPLE_RATE_HZ / SINE_HZ samples (1000 / 5 = 200).
// The table only repeats cleanly if that division is exact.
static_assert(SAMPLE_RATE_HZ % SINE_HZ == 0, "SAMPLE_RATE_HZ must be a multiple of SINE_HZ");
static const uint32_t SINE_TABLE_LEN = SAMPLE_RATE_HZ / SINE_HZ;

// =====================================================================
// The packet, laid out exactly as it goes over the air.
// "packed" stops the compiler from adding padding bytes between fields.
// =====================================================================
struct __attribute__((packed)) Batch {
  uint32_t firstCounter;                 // sample number of words[0]
  uint32_t t0_us;                        // time of words[0], XIAO clock, low 32 bits
  uint16_t period_us;                    // time between consecutive samples
  uint16_t words[SAMPLES_PER_NOTIFY];    // the samples
};
// 4 + 4 + 2 + 5*2 = 20 bytes: fits BLE's default 20-byte limit without any MTU negotiation.
static_assert(sizeof(Batch) == 20, "Batch should be exactly 20 bytes for 5 samples");

// =====================================================================
// State shared between the timer interrupt and loop()
// =====================================================================
static uint16_t sineTable[SINE_TABLE_LEN];   // precomputed wave (no floating point inside the interrupt)
static uint32_t sinePos = 0;                 // where in the table the next sample comes from

static QueueHandle_t batchQueue = nullptr;   // finished packets waiting for loop() to send them
static Batch cur;                            // the packet currently being filled by the interrupt
static uint16_t curPos = 0;                  // how many samples are already in `cur`
static uint32_t sampleCounter = 0;           // total samples made since boot
static volatile uint32_t overruns = 0;       // packets thrown away because the queue was full

static hw_timer_t* timer = nullptr;

static BLECharacteristic* pChar = nullptr;   // the characteristic the S3 subscribes to
static volatile bool deviceConnected = false;

// DEBUG: counters for the once-per-second report
static uint32_t sentThisSecond = 0;          // DEBUG
static uint32_t lastReport = 0;              // DEBUG
static uint16_t lastSentFirstWord = 0;       // DEBUG

// =====================================================================
// Timer interrupt: runs SAMPLE_RATE_HZ times per second.
// Must be short and must not use Serial or floating point.
// =====================================================================
void ARDUINO_ISR_ATTR onTimer() {
  // Starting a new packet? Stamp it with this sample's number and time.
  if (curPos == 0) {
    cur.firstCounter = sampleCounter;
    cur.t0_us = (uint32_t)esp_timer_get_time();
    cur.period_us = 1000000 / SAMPLE_RATE_HZ;
  }

  // ---- The sample. Replace this with your real 12-bit reading later. ----
  cur.words[curPos] = sineTable[sinePos];
  sinePos++;
  if (sinePos >= SINE_TABLE_LEN) sinePos = 0;   // wrap to the start of the next cycle

  curPos++;
  sampleCounter++;

  // Packet full? Hand it to loop() through the queue and start a new one.
  if (curPos >= SAMPLES_PER_NOTIFY) {
    if (xQueueSendFromISR(batchQueue, &cur, nullptr) != pdTRUE) {
      overruns++;   // loop() fell behind for >320 ms; this packet is lost
    }
    curPos = 0;
  }
}

// =====================================================================
// BLE connection events
// =====================================================================
class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* s) override {
    deviceConnected = true;
    //Serial.println("[DEBUG] S3 connected.");      // DEBUG
  }
  void onDisconnect(BLEServer* s) override {
    deviceConnected = false;
    //Serial.println("[DEBUG] S3 disconnected. Advertising again.");   // DEBUG
    // advertiseOnDisconnect(true) in setup() restarts advertising automatically.
  }
};

// =====================================================================
// setup(): runs once at power-up
// =====================================================================
void setup() {
  Serial.begin(115200);
  delay(500);                                                  // DEBUG: give the USB port a moment
  //Serial.println("[DEBUG] Starting " DEVICE_NAME);             // DEBUG

  // Build the sine table once. sin() is fine here: this is not inside the interrupt.
  for (uint32_t i = 0; i < SINE_TABLE_LEN; i++) {
    double phase = 2.0 * M_PI * (double)i / (double)SINE_TABLE_LEN;
    long v = lround(SINE_CENTER + SINE_AMPLITUDE * sin(phase));
    if (v < 0) v = 0;
    if (v > 4095) v = 4095;   // clamp to 12 bits, just in case the settings change
    sineTable[i] = (uint16_t)v;
  }

  // DEBUG: show the settings and a few table values so you can sanity-check the wave
  /*Serial.printf("[DEBUG] sample rate %u Hz, sine %u Hz, %u samples per cycle, %u samples per packet\n",
                (unsigned)SAMPLE_RATE_HZ, (unsigned)SINE_HZ, (unsigned)SINE_TABLE_LEN,
                (unsigned)SAMPLES_PER_NOTIFY);                                         // DEBUG
  Serial.printf("[DEBUG] sine table: [0]=%u [1/4]=%u [1/2]=%u [3/4]=%u\n",
                sineTable[0], sineTable[SINE_TABLE_LEN / 4],
                sineTable[SINE_TABLE_LEN / 2], sineTable[3 * SINE_TABLE_LEN / 4]);    // DEBUG*/

  batchQueue = xQueueCreate(QUEUE_BATCHES, sizeof(Batch));

  // ---- BLE setup ----
  if (!BLEDevice::init(DEVICE_NAME)) {
    //Serial.println("[DEBUG] BLE initialization FAILED");      // DEBUG
    return;
  }
  BLEDevice::setMTU(517);   // allows bigger packets later; not needed for 20-byte packets

  BLEServer* pServer = BLEDevice::createServer();
  pServer->setCallbacks(new ServerCallbacks());
  pServer->advertiseOnDisconnect(true);   // after a disconnect, become findable again

  BLEService* pService = pServer->createService(SERVICE_UUID);
  pChar = pService->createCharacteristic(
      CHARACTERISTIC_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  pChar->addDescriptor(new BLE2902());   // lets the S3 switch notifications on
  pChar->setValue(DEVICE_NAME);          // what a plain "read" returns (e.g. from a phone app)
  pService->start();

  BLEAdvertising* pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);   // the S3 searches for this UUID
  pAdvertising->setScanResponse(true);
  pAdvertising->setMinPreferred(0x06);          // suggest a 7.5-15 ms connection interval
  pAdvertising->setMaxPreferred(0x0C);
  BLEDevice::startAdvertising();
  //Serial.println("[DEBUG] Advertising, waiting for the S3...");   // DEBUG

  // ---- Start sampling: 1 MHz timer tick, alarm every (1e6 / rate) ticks ----
  timer = timerBegin(1000000);
  timerAttachInterrupt(timer, &onTimer);
  timerAlarm(timer, 1000000 / SAMPLE_RATE_HZ, true, 0);   // true = repeat forever

  lastReport = millis();   // DEBUG
}

// =====================================================================
// loop(): takes finished packets from the queue and sends them over BLE
// =====================================================================
void loop() {
  Batch b;
  // Wait up to 10 ms for a packet (the interrupt makes one every 5 ms).
  if (xQueueReceive(batchQueue, &b, pdMS_TO_TICKS(10)) == pdTRUE) {
    if (deviceConnected) {
      pChar->setValue((uint8_t*)&b, sizeof(b));   // put the 20 bytes in the characteristic
      pChar->notify();                            // push them to the S3
      sentThisSecond++;                           // DEBUG
      lastSentFirstWord = b.words[0];             // DEBUG
    }
    // Not connected: the packet is simply discarded (the counter keeps running,
    // so the app will see the gap as missing samples when the S3 reconnects).
  }

  // DEBUG: once-per-second report on this XIAO's own serial port
  if (millis() - lastReport >= 1000) {                                                 // DEBUG
    lastReport = millis();                                                             // DEBUG
    uint32_t ov = overruns;                                                            // DEBUG
    overruns = 0;                                                                      // DEBUG
    /*Serial.printf("[DEBUG] %s | sent %u packets/s (%u samples/s) | overruns %u | "
                  "queued %u | counter %u | last first-sample %u\n",
                  deviceConnected ? "connected" : "NOT connected",
                  (unsigned)sentThisSecond, (unsigned)(sentThisSecond * SAMPLES_PER_NOTIFY),
                  (unsigned)ov, (unsigned)uxQueueMessagesWaiting(batchQueue),
                  (unsigned)sampleCounter, (unsigned)lastSentFirstWord);        */      // DEBUG
    sentThisSecond = 0;                                                                // DEBUG
  }                                                                                    // DEBUG
}
