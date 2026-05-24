#include <RH_RF69.h>

// RF69 init
#define RF69_FREQ 434.0 // 434mhz
#define RF69_CS 20 // cs pin in SPI jst header
#define RF69_INT 0 // RX Pin in UART jst header

uint8_t enc_key[] = { 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08,
                    0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08};

RH_RF69 rf69(RF69_CS, RF69_INT);

// telemetry  vars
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

  // baro/alt data
  float tlmBaroAlt;
  float tlmBaroPres;
  float tlmBaroTem;
  int16_t tlmLidarAlt;

} radiopacket;

struct {
  // pyro shit
  float tlmPyro1;
  float tlmPyro2;

  // gnss stuff
  float tlmGNSSfix;
  float tlmGNSSsats;
  float tlmGNSSposUnc;
  float tlmGNSSvelUnc;

  // servo values
  float tlmServXPos;
  float tlmServXNeg;
  float tlmServYPos;
  float tlmServYNeg;
  float tlmServStatus;

  // tlm general
  float tlmSig;
  int tlmState;

} radiopacket2;


// tlm timing
uint32_t transmitMs; // packet 1
uint32_t transmitMs2; // packet 2

void updatePackets(){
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

  // baro data
  radiopacket.tlmBaroAlt = kalmanalt;
  radiopacket.tlmBaroPres = pres;
  radiopacket.tlmBaroTem = temp_C;
  radiopacket.tlmLidarAlt = lidarAlt;

  // pyro shit
  radiopacket2.tlmPyro1 = py1_state;
  radiopacket2.tlmPyro2 = py2_state;

  // gnss stuff
  radiopacket2.tlmGNSSfix = gnssFix;
  radiopacket2.tlmGNSSsats = gnssSiv;
  radiopacket2.tlmGNSSposUnc = gnssPosUnc;
  radiopacket2.tlmGNSSvelUnc = gnssVelUnc;
 
  // servo values
  radiopacket2.tlmServXPos = 0;
  radiopacket2.tlmServXNeg = 0;
  radiopacket2.tlmServYPos = 0;
  radiopacket2.tlmServYNeg = 0 ;
  radiopacket2.tlmServStatus = 0;

  // tlm general
  radiopacket2.tlmSig = rfmRSSI;
  radiopacket2.tlmState = commandState;


}

void sendPackets(){
  updatePackets();
  
  // sending packet 1
  if (millis() - transmitMs >= 200){
    Serial.println("Packet sent");
    transmitMs = millis();
    rf69.send((uint8_t *)&radiopacket, sizeof(radiopacket));
    rf69.waitPacketSent(0);
  }

  // sending packet 2
  if(millis() - transmitMs2 >= 209){
    transmitMs2 = millis();
    rf69.send((uint8_t *)&radiopacket2, sizeof(radiopacket2));
    rf69.waitPacketSent(0);
  }
}