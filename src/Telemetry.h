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
  uint8_t tlmPyro1;
  uint8_t tlmPyro2;

  // timings
  float tlmVOT;
  float tlmMET;

} radiopacket2; // gnss + baro + lidar 4*12 = 48 bytes

struct {
  // servo values
  int16_t tlmServXPos;
  int16_t tlmServXNeg;
  int16_t tlmServYPos;
  int16_t tlmServYNeg;
  int16_t tlmServStatus;

  // esc
  float tlmESC_Thrttle;

  // tlm general
  float tlmSig;
  int16_t tlmState;

  // bat voltage
  float tlmbatVolt;

  // additional gnss data
  float tlmgnssVelD;
  float tlmgnssAlt;


} radiopacket3; // servos + tlm general + other misc 4*11 = 44 bytes

struct {
  // camera
  int8_t cmdCamState;

  // motors
  int8_t cmdMotorState;

  //calibrations
  int8_t cmdCalibration;
  
  // test
  int8_t cmdVehTest;

  // servo
  // int8_t cmdServoPos;

  // vehicle controls
  int8_t cmdVehControls;

} commandPacket; // packet for vehicle command from telemetry 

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
  BURST_RECEIVE,     // recieving packets ONLY
  BURST_SEND,        // call rf69.send() for current packet
  BURST_WAIT_TX,     // poll radio.mode() - no blocking
  BURST_GAP          // tiny non-blocking pause between packets
};

static BurstState burstState    = BURST_IDLE;
static uint8_t    burstIdx      = 0;          // which packet in the burst
static uint32_t   lastBurstMs   = 0;          // when the last burst started
static uint32_t   gapDeadline   = 0;          // millis() target for gap end
static uint32_t   rxStartMs     = 0;          // when we entered BURST_RECEIVE
static const uint32_t RX_TIMEOUT_MS = 50;     // give up on a partial packet


static bool radioIsReceiving() {
  return rf69.spiRead(RH_RF69_REG_27_IRQFLAGS1) & RH_RF69_IRQFLAGS1_SYNADDRESSMATCH;
}

// function to update the variables in the struct
void updatePackets(){

  /*                                                     STRUCT/PACKET 1            
  --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------*/
  // raw imu data
  radiopacket.tlmAccX = rawax;
  radiopacket.tlmAccY = raway;
  radiopacket.tlmAccZ = rawaz;
  radiopacket.tlmGyroX = gx_deg;
  radiopacket.tlmGyroY = gy_deg;
  radiopacket.tlmGyroZ = gz_deg;

  // imu integrated data
  radiopacket.tlmVelX = intrawvelx;           
  radiopacket.tlmVelY = intrawvely;
  radiopacket.tlmVelZ = intrawvelz;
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
  //                                                     STRUCT/PACKET 3
  
  // servo values
  radiopacket3.tlmServXPos = XPserv_Pos;
  radiopacket3.tlmServXNeg = XMserv_Pos;
  radiopacket3.tlmServYPos = YPserv_Pos;
  radiopacket3.tlmServYNeg = YMserv_Pos;
  radiopacket3.tlmServStatus = servoStatus;

  //esc
  radiopacket3.tlmESC_Thrttle = ESC_Throttle;

  // tlm general
  radiopacket3.tlmSig = rfmRSSI;
  radiopacket3.tlmState = state;

  // bat voltage
  radiopacket3.tlmbatVolt = bVolt;

  // additional gnss data
  radiopacket3.tlmgnssVelD = gnssVelZ;
  radiopacket3.tlmgnssAlt = gnssAlt;

}

// ========== Ground Command Dispatch Table ================

static const uint8_t UPLINK_SIZES[] = {
  sizeof(commandPacket),
};
static const uint8_t UPLINK_COUNT =
  sizeof(UPLINK_SIZES) / sizeof(UPLINK_SIZES[0]);

// =======================================================

void PerformGroundCommand(const uint8_t* buf, uint8_t len) {
  memcpy(&commandPacket, buf, len); // copy data to struct
  
  // perform tasks

  // ============== CAMERA ===================
  switch(commandPacket.cmdCamState){
    
    case 0:

      oneLoop = 0;
      offCamera(22, 23);
      Serial.println("COMMAND RECIEVED - CAMERA OFF");
      commandPacket.cmdCamState = -1;
      break;

    case 1:

      onCamera(22);
      Serial.println("COMMAND RECIEVED - CAMERA ON");
      commandPacket.cmdCamState = -1;
      break;

  }
  // =========================================

  // ============== SERVO ===================
  // switch(commandPacket.cmdServoPos){
  
  //   case 0:

  //     Serial.println("COMMAND RECIEVED - SERVO POSITION -1");
  //     commandPacket.cmdServoPos = -1;
  //     break;

  //   case 1:

  //     Serial.println("COMMAND RECIEVED - SERVO POSITION -2");
  //     commandPacket.cmdServoPos = -1;
  //     break;
    
  //   case 2:

  //     Serial.println("COMMAND RECIEVED - SERVO POSITION -3");
  //     commandPacket.cmdServoPos = -1;
  //     break;
      
    
  //   case 3:

  //     Serial.println("COMMAND RECIEVED - SERVO POSITION +1");
  //     commandPacket.cmdServoPos = -1;
  //     break;
      

  //   case 4:

  //     Serial.println("COMMAND RECIEVED - SERVO POSITION +2");
  //     commandPacket.cmdServoPos = -1;
  //     break;
      

  //   case 5:

  //     Serial.println("COMMAND RECIEVED - SERVO POSITION +3");
  //     commandPacket.cmdServoPos = -1;
  //     break;
    
  // }
  // // =========================================


  // ============== MOTORS ===================
  switch(commandPacket.cmdMotorState){
    
    case 7:

      ESC_Throttle = 10;
      Serial.println("COMMAND RECIEVED - MOTOR THRUST 70%");
      commandPacket.cmdMotorState = -1;
      break;

    case 2:

      ESC_Throttle = 4;
      Serial.println("COMMAND RECIEVED - MOTOR THRUST 20%");
      commandPacket.cmdMotorState = -1;
      break;
    
    case 0:

      ESC_Throttle = 0;
      Serial.println("COMMAND RECIEVED - MOTOR THRUST 0%");
      commandPacket.cmdMotorState = -1;
      break;
      
  }
  // =========================================


  // ============== CALIBRATION ===================
  switch(commandPacket.cmdCalibration){
    
    case 0:

      Serial.println("COMMAND RECIEVED - ACCELEROMETER CALIBRATION");
      commandPacket.cmdCalibration = -1;
      break;

    case 1:

      gyroBiasedOnce = 0;
      debiasGyro();
      Serial.println("COMMAND RECIEVED - GYROSCOPE CALIBRATION");
      commandPacket.cmdCalibration = -1;
      break;
    
    case 2:

      zeroOri();
      Serial.println("COMMAND RECIEVED - ORIENTATION CALIBRATION");
      commandPacket.cmdCalibration = -1;
      break;

    case 3:

      Serial.println("COMMAND RECIEVED - LIDAR CALIBRATION");
      lidarBiased = false;
      debiasLiDar();
      commandPacket.cmdCalibration = -1;
      break;
      
  }
  // =============================================


  // ============== VEHICLE TESTS ===================
  switch(commandPacket.cmdVehTest){
    
    case 0:

      Serial.println("COMMAND RECIEVED - TVC TEST");
      startupOne = 0;
      angleNum = 0;
      commandPacket.cmdVehTest = -1;
      break;

    case 1:

      Serial.println("COMMAND RECIEVED - MOTOR TEST");
      commandPacket.cmdVehTest = -1;
      break;
      
  }
  // ==================================================


  // ============== VEHICLE CONTROLS ===================
  switch(commandPacket.cmdVehControls){
    
    case 0:

      Serial.println("COMMAND RECIEVED - AUTO LAUNCH");
      liftoffSignal = 5;
      commandPacket.cmdVehControls = -1;
      break;

    case 1:

      Serial.println("COMMAND RECIEVED - LAND VEHICLE");
      abortSignal = true;
      commandPacket.cmdVehControls = -1;
      break;
      
  }
  // =====================================================

}


void sendPackets() {
  switch (burstState) {

    // ----------------------------------------------------------
     case BURST_IDLE: {
      // a complete packet is waiting, or one is mid-air: go receive it
      if (rf69.available() || radioIsReceiving()) {
        rxStartMs  = millis();
        burstState = BURST_RECEIVE;
        break;
      }

      if (millis() - lastBurstMs >= 500) {
        updatePackets();              // snapshot sensor data once per burst
        lastBurstMs = millis();
        burstIdx    = 0;
        burstState  = BURST_SEND;
      }
      break;
    }

    case BURST_RECEIVE: {
      // listen for ground command
      if (rf69.available()) {
        uint8_t buf[RH_RF69_MAX_MESSAGE_LEN];
        uint8_t len = sizeof(buf);
        if (rf69.recv(buf, &len) && len > 0) {
          PerformGroundCommand(buf, len);
          Serial.println("packet recvd");
        }
      }
      else if (millis() - rxStartMs > RX_TIMEOUT_MS) {
        burstState = BURST_IDLE;               // partial/garbled packet, bail out
      }
      break;
    }

    // ----------------------------------------------------------
    // case BURST_SEND: {
    //   if (burstIdx >= BURST_COUNT) { // all packets sent
    //     burstState = BURST_IDLE;
    //     break;
    //   }

    //   const BurstEntry& e = BURST_ENTRIES[burstIdx];

    //   // Validate size — rf69.send() silently returns false if > 60
    //   if (e.len > RH_RF69_MAX_MESSAGE_LEN) {
    //     Serial.print(F("ERROR: packet "));
    //     Serial.print(burstIdx);
    //     Serial.print(F(" is "));
    //     Serial.print(e.len);
    //     Serial.println(F(" bytes — exceeds 60-byte limit, skipped"));
    //     burstIdx++;
    //     break;  // skip this packet, try the next one next loop
    //   }

    //   if (rf69.send(e.ptr, e.len)) {
    //     burstState = BURST_WAIT_TX;

    //   } else {
    //     // send() failed (radio busy or error) — retry next loop
    //     Serial.print(F("WARN: send() busy for packet "));
    //     Serial.println(burstIdx);
    //   }
    //   break;
    // }

    case BURST_SEND: {
      if (burstIdx >= BURST_COUNT) { burstState = BURST_IDLE; break; }
      const BurstEntry& e = BURST_ENTRIES[burstIdx];
      if (e.len > RH_RF69_MAX_MESSAGE_LEN) { burstIdx++; break; }

      // guard: only attempt send if we're confident the radio is truly idle
      if (rf69.mode() == RHGenericDriver::RHModeTx) {
        // stuck — bail this burst rather than risk a blocking call
        burstState = BURST_IDLE;
        break;
      }

      if (rf69.send(e.ptr, e.len)) {
        burstState = BURST_WAIT_TX;
      }
      break;
    }

    // ----------------------------------------------------------
    case BURST_WAIT_TX: {
      // Poll radio mode — returns immediately if still transmitting
      if (rf69.mode() != RHGenericDriver::RHModeTx) {
        // TX complete — start inter-packet gap
        gapDeadline = millis() + 7;
        burstIdx++;
        burstState  = BURST_GAP;
      }
      break;
    }

    // ----------------------------------------------------------
    case BURST_GAP: {
      // Non-blocking pause before sending the next packet
      if (millis() >= gapDeadline) {
        burstState = BURST_SEND;
      }
      break;
    }
  }
}