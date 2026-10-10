#include "I2CTransfer.h"

// padbeacon defines
I2CTransfer PadBeacon;

unsigned long lastSend = 0;

#pragma pack(push, 1) // identical byte layout and size
struct __attribute__((packed)) {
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

struct __attribute__((packed)) {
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

struct __attribute__((packed)) {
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

} radiopacket3; // servos + tlm general + other misc

struct __attribute__((packed)) {
  // camera
  int8_t cmdCamState = -1;

  // motors
  int8_t cmdMotorState = -1;

  //calibrations
  int8_t cmdCalibration = -1;
  
  // test
  int8_t cmdVehTest = -1;

  // servo
  // int8_t cmdServoPos;

  // vehicle controls
  int8_t cmdVehControls = -1;

  // transmission stuff
  uint8_t cmdID;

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

uint32_t tlmTimes;

// performing ground commands
void PerformGroundCommand() {
  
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

uint8_t lastCmdID = 50; // runs once on bootup :/ lets see how this goes
bool firstPacket = true;

void sendData(){

  // updating telemetry packets with real data
  updatePackets();

  // use this variable to keep track of how many
  // bytes we're stuffing in the transmit buffer
  uint16_t sendSize = 0;

  ///////////////////////////////////////// Stuff buffer with struct
  sendSize = PadBeacon.txObj(radiopacket, sendSize);

  sendSize = PadBeacon.txObj(radiopacket2, sendSize);

  sendSize = PadBeacon.txObj(radiopacket3, sendSize);

  ///////////////////////////////////////// Send buffer
  if (millis() - tlmTimes >= 100){
    tlmTimes = millis();
    PadBeacon.sendData(sendSize);
  }
  
  if (Wire.requestFrom(0x09, sizeof(commandPacket)) == sizeof(commandPacket)) {
    Wire.readBytes((uint8_t*)&commandPacket, sizeof(commandPacket));
  

    if (commandPacket.cmdID != lastCmdID) {
      lastCmdID = commandPacket.cmdID;
      PerformGroundCommand();                  // runs once per button press
    }
  }
}