// ================================================================
//  RFM69 BURST TRANSMITTER — with uplink command receive
//  Non-blocking throughout.
// ================================================================

#include <RH_RF69.h>

// ----------------------------------------------------------------
//  Pins / radio config
// ----------------------------------------------------------------
#define RF69_FREQ   434.0
#define RF69_CS      20
#define RF69_INT      3
#define TX_POWER     20

uint8_t enc_key[] = {
  0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08,
  0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08
};

RH_RF69 rf69(RF69_CS, RF69_INT);

// ----------------------------------------------------------------
//  Burst timing
// ----------------------------------------------------------------
#define BURST_INTERVAL_MS    200
#define INTER_PACKET_GAP_MS    5

// ================================================================
//  DOWNLINK STRUCTS  (transmitter → receiver)
// ================================================================
#pragma pack(push, 1)

struct Packet1_t {
  float tlmAccX,  tlmAccY,  tlmAccZ;
  float tlmGyroX, tlmGyroY, tlmGyroZ;
  float tlmVelX,  tlmVelY,  tlmVelZ;
  float tlmOriX,  tlmOriY,  tlmOriZ;
  float tlmBaroAlt, tlmBaroPres, tlmBaroTem;
  // 15 × 4 = 60 bytes — at the hard limit, do not add fields here
} radiopacket;

struct Packet2_t {
  float tlmPyro1, tlmPyro2;
  float tlmGNSSfix, tlmGNSSsats, tlmGNSSposUnc, tlmGNSSvelUnc;
  float tlmServXPos, tlmServXNeg, tlmServYPos, tlmServYNeg;
  float tlmServStatus;
  float tlmSig;
  float tlmVbat;
  // 13 × 4 = 52 bytes
} radiopacket2;

struct Packet3_t {
  int16_t tlmLidarAlt;
  int32_t tlmState;
  // 6 bytes
} radiopacket3;

// ================================================================
//  UPLINK STRUCT  (receiver → transmitter)
// ================================================================
struct CmdPacket_t {
  uint8_t cmdArm;        // 1 = armed, 0 = safe
  uint8_t cmdAbort;      // 1 = abort
  float   cmdSetpoint;   // generic setpoint / parameter
  // 6 bytes
} cmdPacket;

#pragma pack(pop)

// ================================================================
//  DOWNLINK BURST REGISTRY
//  To add a new downlink struct: one line here.
// ================================================================
struct BurstEntry {
  const uint8_t* ptr;
  uint8_t        len;
};
#define PKT(s) { (const uint8_t*)&(s), (uint8_t)sizeof(s) }

static const BurstEntry BURST_ENTRIES[] = {
  PKT(radiopacket),
  PKT(radiopacket2),
  PKT(radiopacket3),
};
static const uint8_t BURST_COUNT =
  sizeof(BURST_ENTRIES) / sizeof(BURST_ENTRIES[0]);

// ================================================================
//  UPLINK DISPATCH TABLE
//  Maps received packet size → which struct it belongs to.
//  Add a row when you add a new uplink struct.
// ================================================================
static const uint8_t UPLINK_SIZES[] = {
  sizeof(cmdPacket),
};
static const uint8_t UPLINK_COUNT =
  sizeof(UPLINK_SIZES) / sizeof(UPLINK_SIZES[0]);

// ================================================================
//  BURST STATE MACHINE
// ================================================================
enum BurstState : uint8_t {
  BURST_IDLE,
  BURST_SEND,
  BURST_WAIT_TX,
  BURST_GAP
};

static BurstState burstState  = BURST_IDLE;
static uint8_t    burstIdx    = 0;
static uint32_t   lastBurstMs = 0;
static uint32_t   gapDeadline = 0;

// ================================================================
//  updatePackets() — fill downlink structs from sensor variables
// ================================================================
void updatePackets() {
  // ---- Packet 1 ----
  radiopacket.tlmAccX      = kalmanaxb;
  radiopacket.tlmAccY      = kalmanay;
  radiopacket.tlmAccZ      = kalmanaz;
  radiopacket.tlmGyroX     = gx_rads;
  radiopacket.tlmGyroY     = gy_rads;
  radiopacket.tlmGyroZ     = gz_rads;
  radiopacket.tlmVelX      = kalmanvelx;
  radiopacket.tlmVelY      = kalmanvely;
  radiopacket.tlmVelZ      = kalmanvelz;
  radiopacket.tlmOriX      = oriX;
  radiopacket.tlmOriY      = oriY;
  radiopacket.tlmOriZ      = oriZ;
  radiopacket.tlmBaroAlt   = kalmanalt;
  radiopacket.tlmBaroPres  = pres;
  radiopacket.tlmBaroTem   = temp_C;

  // ---- Packet 2 ----
  radiopacket2.tlmPyro1      = py1_state;
  radiopacket2.tlmPyro2      = py2_state;
  radiopacket2.tlmGNSSfix    = gnssFix;
  radiopacket2.tlmGNSSsats   = gnssSiv;
  radiopacket2.tlmGNSSposUnc = gnssPosUnc;
  radiopacket2.tlmGNSSvelUnc = gnssVelUnc;
  radiopacket2.tlmServXPos   = 0;
  radiopacket2.tlmServXNeg   = 0;
  radiopacket2.tlmServYPos   = 0;
  radiopacket2.tlmServYNeg   = 0;
  radiopacket2.tlmServStatus = 0;
  radiopacket2.tlmSig        = rfmRSSI;
  radiopacket2.tlmVbat       = readBatVoltage();

  // ---- Packet 3 ----
  radiopacket3.tlmLidarAlt = lidarAlt;
  radiopacket3.tlmState    = commandState;
}

// ================================================================
//  readBatVoltage()
// ================================================================
#define VBAT_PIN  A0
#define ADC_REF   3.3   // tune until it matches your multimeter

float readBatVoltage() {
  float vPin = analogRead(VBAT_PIN) * (ADC_REF / 1023.0f);
  return vPin * ((86600.0f + 30100.0f) / 30100.0f);
}

// ================================================================
//  uplinkDispatch() — called when a packet is received
// ================================================================
void uplinkDispatch(const uint8_t* buf, uint8_t len) {
  int8_t idx = -1;
  for (uint8_t i = 0; i < UPLINK_COUNT; i++) {
    if (len == UPLINK_SIZES[i]) { idx = i; break; }
  }

  if (idx < 0) {
    Serial.print(F("WARN: unknown uplink size="));
    Serial.println(len);
    return;
  }

  switch (idx) {
    case 0:
      memcpy(&cmdPacket, buf, len);
      onCmdPacket();
      break;
    // case 1: memcpy(&cmdPacket2, buf, len); onCmdPacket2(); break;
  }
}

// ================================================================
//  onCmdPacket() — act on received command
// ================================================================
void onCmdPacket() {
  Serial.print(F("[CMD] arm="));      Serial.print(cmdPacket.cmdArm);
  Serial.print(F(" abort="));         Serial.print(cmdPacket.cmdAbort);
  Serial.print(F(" setpoint="));      Serial.println(cmdPacket.cmdSetpoint);

  // Act on the command:
  // if (cmdPacket.cmdAbort) triggerAbort();
  // if (cmdPacket.cmdArm)   armPyros();
}

// ================================================================
//  burstUpdate() — call every loop iteration, never blocks
// ================================================================
void burstUpdate() {
  switch (burstState) {

    case BURST_IDLE:
      // Listen for uplink commands while waiting for next burst
      if (rf69.available()) {
        uint8_t buf[RH_RF69_MAX_MESSAGE_LEN];
        uint8_t len = sizeof(buf);
        if (rf69.recv(buf, &len) && len > 0) {
          uplinkDispatch(buf, len);
        }
      }

      if (millis() - lastBurstMs >= BURST_INTERVAL_MS) {
        updatePackets();
        lastBurstMs = millis();
        burstIdx    = 0;
        burstState  = BURST_SEND;
      }
      break;

    case BURST_SEND: {
      if (burstIdx >= BURST_COUNT) {
        burstState = BURST_IDLE;
        break;
      }

      const BurstEntry& e = BURST_ENTRIES[burstIdx];

      if (e.len > RH_RF69_MAX_MESSAGE_LEN) {
        Serial.print(F("ERROR: packet["));
        Serial.print(burstIdx);
        Serial.print(F("] = "));
        Serial.print(e.len);
        Serial.println(F(" bytes, exceeds 60 — skipped"));
        burstIdx++;
        break;
      }

      if (rf69.send(e.ptr, e.len)) {
        burstState = BURST_WAIT_TX;
      }
      // else radio busy — retry next loop iteration
      break;
    }

    case BURST_WAIT_TX:
      if (rf69.mode() != RHGenericDriver::RHModeTx) {
        gapDeadline = millis() + INTER_PACKET_GAP_MS;
        burstIdx++;
        burstState = BURST_GAP;
      }
      break;

    case BURST_GAP:
      if (millis() >= gapDeadline) {
        burstState = BURST_SEND;
      }
      break;
  }
}

// ================================================================
//  SETUP
// ================================================================
void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000);
  Serial.println(F("\n=== RFM69 TRANSMITTER ==="));

  if (!rf69.init()) {
    Serial.println(F("FATAL: RFM69 init failed")); while (1);
  }
  if (!rf69.setFrequency(RF69_FREQ)) {
    Serial.println(F("FATAL: setFrequency failed")); while (1);
  }

  rf69.setTxPower(TX_POWER, true);
  rf69.setEncryptionKey(enc_key);

  // Print downlink packet sizes — catch the 60-byte limit early
  Serial.println(F("Downlink packets:"));
  for (uint8_t i = 0; i < BURST_COUNT; i++) {
    Serial.print(F("  packet[")); Serial.print(i);
    Serial.print(F("] = ")); Serial.print(BURST_ENTRIES[i].len);
    Serial.print(F(" bytes"));
    if (BURST_ENTRIES[i].len > RH_RF69_MAX_MESSAGE_LEN)
      Serial.print(F("  *** EXCEEDS LIMIT ***"));
    Serial.println();
  }

  Serial.print(F("Uplink expects: "));
  Serial.print(sizeof(cmdPacket));
  Serial.println(F(" byte CmdPacket"));
  Serial.println();
}

// ================================================================
//  LOOP
// ================================================================
void loop() {
  burstUpdate();
  // all your other non-blocking tasks here
}