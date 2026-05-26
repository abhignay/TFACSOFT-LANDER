  // ================================================================
  //  RFM69 BURST TRANSMITTER — non-blocking, queue-based
  //
  //  All structs are registered in ONE array.
  //  Adding a new struct = one line.
  //  No waitPacketSent(), no delay(), no blocking anywhere.
  //  Polls radio.mode() to detect TX complete.
  // ================================================================
  #include <Arduino.h>
  #include <RH_RF69.h>

  // ----------------------------------------------------------------
  //  Pins / radio config
  // ----------------------------------------------------------------
  #define RF69_FREQ   434.0
  #define RF69_CS      20
  #define RF69_INT      3
  #define TX_POWER     20    // dBm; set true below for HCW variant

  uint8_t enc_key[] = {
    0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08,
    0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08
  };

  RH_RF69 rf69(RF69_CS, RF69_INT);

  // ----------------------------------------------------------------
  //  Burst timing
  // ----------------------------------------------------------------
  #define BURST_INTERVAL_MS   200   // how often to send the full burst
  #define INTER_PACKET_GAP_MS   5   // non-blocking gap between packets
                                    // keeps the receiver's FIFO from
                                    // being hammered back-to-back

  // ================================================================
  //  YOUR STRUCTS
  //  #pragma pack(1) removes compiler padding so sizeof is exact
  //  and byte layout is identical on transmitter and receiver.
  // ================================================================

  #pragma pack(push, 1)

  struct {
    float tlmAccX,  tlmAccY,  tlmAccZ;
    float tlmGyroX, tlmGyroY, tlmGyroZ;
    float tlmVelX,  tlmVelY,  tlmVelZ;
    float tlmOriX,  tlmOriY,  tlmOriZ;
    float tlmBaroAlt, tlmBaroPres, tlmBaroTem;
    // 15 × 4 = 60 bytes — right at the RFM69 limit.
    // If you add a field here, move one to radiopacket2.
  } radiopacket;

  struct {
    float tlmPyro1, tlmPyro2;
    float tlmGNSSfix, tlmGNSSsats, tlmGNSSposUnc, tlmGNSSvelUnc;
    float tlmServXPos, tlmServXNeg, tlmServYPos, tlmServYNeg;
    float tlmServStatus;
    float tlmSig;
    // 12 × 4 = 48 bytes
  } radiopacket2;

  struct {
    int16_t tlmLidarAlt;
    int32_t tlmState;      // use int32_t, not int — size is explicit
    // 6 bytes
  } radiopacket3;

  // Add new structs here — then add one line to BURST_ENTRIES below

  #pragma pack(pop)

  // ================================================================
  //  BURST QUEUE
  //  To add a struct: add one line to this array.
  //  Order = transmission order within each burst.
  // ================================================================
  struct BurstEntry {
    const uint8_t* ptr;
    uint8_t        len;
  };

  // Macro so you don't have to repeat the cast every time
  #define PKT(s)  { (const uint8_t*)&(s), sizeof(s) }

  static const BurstEntry BURST_ENTRIES[] = {
    PKT(radiopacket),
    PKT(radiopacket2),
    PKT(radiopacket3),
    // PKT(radiopacket4),   ← just uncomment to add more
    // PKT(radiopacket5),
  };

  static const uint8_t BURST_COUNT =
    (uint8_t)(sizeof(BURST_ENTRIES) / sizeof(BURST_ENTRIES[0]));

  // ================================================================
  //  BURST STATE MACHINE
  // ================================================================
  enum BurstState : uint8_t {
    BURST_IDLE,        // waiting for the next interval
    BURST_SEND,        // call rf69.send() for current packet
    BURST_WAIT_TX,     // poll radio.mode() — no blocking
    BURST_GAP          // tiny non-blocking pause between packets
  };

  static BurstState burstState    = BURST_IDLE;
  static uint8_t    burstIdx      = 0;          // which packet in the burst
  static uint32_t   lastBurstMs   = 0;          // when the last burst started
  static uint32_t   gapDeadline   = 0;          // millis() target for gap end

  // ================================================================
  //  updatePackets() — fill structs from your sensor variables
  // ================================================================
  void updatePackets() {
    // radiopacket.tlmAccX      = kalmanaxb;
    // radiopacket.tlmAccY      = kalmanay;
    // radiopacket.tlmAccZ      = kalmanaz;
    // radiopacket.tlmGyroX     = gx_rads;
    // radiopacket.tlmGyroY     = gy_rads;
    // radiopacket.tlmGyroZ     = gz_rads;
    // radiopacket.tlmVelX      = kalmanvelx;
    // radiopacket.tlmVelY      = kalmanvely;
    // radiopacket.tlmVelZ      = kalmanvelz;
    // radiopacket.tlmOriX      = oriX;
    // radiopacket.tlmOriY      = oriY;
    // radiopacket.tlmOriZ      = oriZ;
    // radiopacket.tlmBaroAlt   = kalmanalt;
    // radiopacket.tlmBaroPres  = pres;
    // radiopacket.tlmBaroTem   = temp_C;

    // radiopacket2.tlmPyro1      = py1_state;
    // radiopacket2.tlmPyro2      = py2_state;
    // radiopacket2.tlmGNSSfix    = gnssFix;
    // radiopacket2.tlmGNSSsats   = gnssSiv;
    // radiopacket2.tlmGNSSposUnc = gnssPosUnc;
    // radiopacket2.tlmGNSSvelUnc = gnssVelUnc;
    // radiopacket2.tlmServXPos   = 0;
    // radiopacket2.tlmServXNeg   = 0;
    // radiopacket2.tlmServYPos   = 0;
    // radiopacket2.tlmServYNeg   = 0;
    // radiopacket2.tlmServStatus = 0;
    // radiopacket2.tlmSig        = rfmRSSI;

    // radiopacket3.tlmLidarAlt = lidarAlt;
    // radiopacket3.tlmState    = commandState;
  }

  // ================================================================
  //  burstUpdate() — call every loop iteration
  //
  //  This is the only function you need to call from loop().
  //  It returns immediately in every state — zero blocking.
  // ================================================================
  void burstUpdate() {
    switch (burstState) {

      // ----------------------------------------------------------
      case BURST_IDLE:
        if (millis() - lastBurstMs >= BURST_INTERVAL_MS) {
          updatePackets();              // snapshot sensor data once per burst
          lastBurstMs = millis();
          burstIdx    = 0;
          burstState  = BURST_SEND;
        }
        break;

      // ----------------------------------------------------------
      case BURST_SEND: {
        if (burstIdx >= BURST_COUNT) { // all packets sent
          burstState = BURST_IDLE;
          break;
        }

        const BurstEntry& e = BURST_ENTRIES[burstIdx];

        // Validate size — rf69.send() silently returns false if > 60
        if (e.len > RH_RF69_MAX_MESSAGE_LEN) {
          Serial.print(F("ERROR: packet "));
          Serial.print(burstIdx);
          Serial.print(F(" is "));
          Serial.print(e.len);
          Serial.println(F(" bytes — exceeds 60-byte limit, skipped"));
          burstIdx++;
          break;  // skip this packet, try the next one next loop
        }

        if (rf69.send(e.ptr, e.len)) {
          burstState = BURST_WAIT_TX;
        } else {
          // send() failed (radio busy or error) — retry next loop
          Serial.print(F("WARN: send() busy for packet "));
          Serial.println(burstIdx);
        }
        break;
      }

      // ----------------------------------------------------------
      case BURST_WAIT_TX:
        // Poll radio mode — returns immediately if still transmitting
        if (rf69.mode() != RHGenericDriver::RHModeTx) {
          // TX complete — start inter-packet gap
          gapDeadline = millis() + INTER_PACKET_GAP_MS;
          burstIdx++;
          burstState  = BURST_GAP;
        }
        break;

      // ----------------------------------------------------------
      case BURST_GAP:
        // Non-blocking pause before sending the next packet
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

    if (!rf69.init()) {
      Serial.println(F("FATAL: RFM69 init failed"));
      while (1);
    }
    if (!rf69.setFrequency(RF69_FREQ)) {
      Serial.println(F("FATAL: setFrequency failed"));
      while (1);
    }

    rf69.setTxPower(TX_POWER, true);      // true = RFM69HCW high-power
    rf69.setEncryptionKey(enc_key);       // was missing before — needed!

    Serial.print(F("Burst of "));
    Serial.print(BURST_COUNT);
    Serial.print(F(" packets every "));
    Serial.print(BURST_INTERVAL_MS);
    Serial.println(F(" ms"));

    // Print packet sizes so you catch the 60-byte limit early
    for (uint8_t i = 0; i < BURST_COUNT; i++) {
      Serial.print(F("  packet["));
      Serial.print(i);
      Serial.print(F("] = "));
      Serial.print(BURST_ENTRIES[i].len);
      Serial.print(F(" bytes"));
      if (BURST_ENTRIES[i].len > RH_RF69_MAX_MESSAGE_LEN) {
        Serial.print(F("  *** EXCEEDS LIMIT — will be skipped!"));
      }
      Serial.println();
    }
  }

  // ================================================================
  //  LOOP — zero blocking calls
  // ================================================================
  void loop() {
    burstUpdate();

    // Everything else runs freely — burstUpdate() never stalls
    // your IMU reads, state machine, servo updates, etc.
  }