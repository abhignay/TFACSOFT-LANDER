#include <RH_RF69.h>

// RF69 init
#define RF69_FREQ 434.0 // 434mhz
#define RF69_CS 20 // cs pin in SPI jst header
#define RF69_INT 0 // RX Pin in UART jst header 0, or 3 if using lora jst header

uint8_t enc_key[] = { 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08,
                    0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08};

RH_RF69 rf69(RF69_CS, RF69_INT);

// telemetry  vars

#pragma pack(push, 1) // identical byte layout and size
struct {
  // raw imu data
  float tlmAccX;
  float tlmAccY;
  float tlmAccZ;
  float tlmGyroX;
  float tlmGyroY;
  float tlmGyroZ;

  // imu integrated data
  float tlmVelX;
  float tlmVelY;
  float tlmVelZ;
  float tlmOriX;
  float tlmOriY;
  float tlmOriZ;
  float tlmposXi;

} radiopacket; // inertial data 4*13 = 52 bytes

struct {
  // gnss stuff
  float tlmGNSSfix;
  float tlmGNSSsats;
  float tlmGNSSposUnc;
  float tlmGNSSvelUnc;

  // baro
  float tlmBaroAlt;
  float tlmBaroPres;
  float tlmBaroTem;

  // lidar
  int16_t tlmLidarAlt;

  // pyro shit
  float tlmPyro1;
  float tlmPyro2;

  // timings
  float tlmVOT;
  float tlmMET;

} radiopacket2; // gnss + baro + lidar 4*12 = 48 bytes

struct {
  // servo values
  uint8_t tlmServXPos;
  uint8_t tlmServXNeg;
  uint8_t tlmServYPos;
  uint8_t tlmServYNeg;
  int16_t tlmServStatus;

  // esc
  float tlmESC_Thrttle;

  // tlm general
  float tlmSig;
  int16_t tlmState;

  // bat voltage
  float tlmbatVolt;

} radiopacket3; // servos + tlm general + other misc

#pragma pack(pop)


// tlm timing
uint32_t transmitMs; // packet 1

// packets are sent in a "burst" structured as a queue
struct BurstEntry {
  const uint8_t* ptr; // the packet struct
  uint8_t len; // length of packet
};

// macro for packet and size
#define PKT(s)  { (const uint8_t*)&(s), sizeof(s) }

static const BurstEntry BURST_ENTRIES[] = {
  // all the packets we need
  PKT(radiopacket),
  PKT(radiopacket2),
  PKT(radiopacket3),
};

static const uint8_t BURST_COUNT = 
  (uint8_t)(sizeof(BURST_ENTRIES) / sizeof(BURST_ENTRIES[0]));

//  BURST STATE MACHINE

enum BurstState : uint8_t {
  BURST_IDLE,        // waiting for the next interval
  BURST_SEND,        // call rf69.send() for current packet
  BURST_WAIT_TX,     // poll radio.mode() - no blocking
  BURST_GAP          // tiny non-blocking pause between packets
};

static BurstState burstState    = BURST_IDLE;
static uint8_t    burstIdx      = 0;          // which packet in the burst
static uint32_t   lastBurstMs   = 0;          // when the last burst started
static uint32_t   gapDeadline   = 0;          // millis() target for gap end

// function to update the variables in the struct
void updatePackets(){

  /*                                                     STRUCT/PACKET 1            
  --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------*/
  // raw imu data
  radiopacket.tlmAccX = kalmanaxb;
  radiopacket.tlmAccY = kalmanay;
  radiopacket.tlmAccZ = kalmanaz;
  radiopacket.tlmGyroX = gx_rads;
  radiopacket.tlmGyroY = gy_rads;
  radiopacket.tlmGyroZ = gz_rads;

  // imu integrated data
  radiopacket.tlmVelX = kalmanvelx;           
  radiopacket.tlmVelY = kalmanvely;
  radiopacket.tlmVelZ = kalmanvelz;
  radiopacket.tlmOriX = oriX;
  radiopacket.tlmOriY = oriY;
  radiopacket.tlmOriZ = oriZ;
  radiopacket.tlmposXi = inertposX;

  /*--------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------*/
  //                                                     STRUCT/PACKET 2
  
  // gnss stuff
  radiopacket2.tlmGNSSfix = gnssFix;
  radiopacket2.tlmGNSSsats = gnssSiv;
  radiopacket2.tlmGNSSposUnc = gnssPosUnc;
  radiopacket2.tlmGNSSvelUnc = gnssVelUnc;

  // baro data
  radiopacket2.tlmBaroAlt = kalmanalt;
  radiopacket2.tlmBaroPres = pres;
  radiopacket2.tlmBaroTem = temp_C;

  // lidar
  radiopacket2.tlmLidarAlt = lidarAlt;

  // pyro shit
  radiopacket2.tlmPyro1 = py1_state;
  radiopacket2.tlmPyro2 = py2_state;

  // timings
  radiopacket2.tlmVOT = ontime;
  radiopacket2.tlmMET = flightTime;

  /*--------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------*/
  //                                                     STRUCT/PACKET 2
  
  // servo values
  radiopacket3.tlmServXPos = 0;
  radiopacket3.tlmServXNeg = 0;
  radiopacket3.tlmServYPos = 0;
  radiopacket3.tlmServYNeg = 0;
  radiopacket3.tlmServStatus = servoStatus;

  //esc
  radiopacket3.tlmESC_Thrttle = ESC_Throttle;

  // tlm general
  radiopacket3.tlmSig = rfmRSSI;
  radiopacket3.tlmState = state;

  // bat voltage
  radiopacket3.tlmbatVolt = bVolt;

}


void sendPackets() {
  switch (burstState) {

    // ----------------------------------------------------------
    case BURST_IDLE:
      if (millis() - lastBurstMs >= 200) {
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
        gapDeadline = millis() + 5;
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