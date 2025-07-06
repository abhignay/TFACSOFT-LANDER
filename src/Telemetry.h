#include <RH_RF69.h>

// RF69 init
#define RF69_FREQ 434.0 // 434mhz
#define RF69_CS 20
#define RF69_INT 0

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

  // baro data
  float tlmBaroAlt;
  float tlmBaroPres;
  float tlmBaroTem;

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
  float tlmWDT;
  float tlmSig;
  float tlmRate;
  
} radiopacket;


// tlm timing
uint32_t transmitMs;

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

  // pyro shit
  radiopacket.tlmPyro1 = py1_state;
  radiopacket.tlmPyro2 = py2_state;

  // gnss stuff
  radiopacket.tlmGNSSfix = gnssFix;
  radiopacket.tlmGNSSsats = gnssSiv;
  radiopacket.tlmGNSSposUnc;
  radiopacket.tlmGNSSvelUnc;
 
  // servo values
  radiopacket.tlmServXPos;
  radiopacket.tlmServXNeg;
  radiopacket.tlmServYPos;
  radiopacket.tlmServYNeg;
  radiopacket.tlmServStatus;

  // tlm general
  radiopacket.tlmWDT;
  radiopacket.tlmSig;
  radiopacket.tlmRate;

}

void sendPackets(){
  // tlm packet data update
  // radiopacket.countDown = countDWN;
  // radiopacket.holdStatus = digitalRead(holdButton);
  // radiopacket.armStatus = digitalRead(armButton);
  
  // send packets
  if (millis() - transmitMs >= 500){
    transmitMs = millis();
    rf69.send((uint8_t *)&radiopacket, sizeof(radiopacket));
    rf69.waitPacketSent();
  }
}

void recvPackets(){
  if (rf69.available()) {
    // Should be a message for us now
    uint8_t buf[RH_RF69_MAX_MESSAGE_LEN];
    uint8_t len = sizeof(buf);
    if (rf69.recv(buf, &len)) {
      if (len == sizeof(radiopacket)) {  // Ensure correct size
        memcpy(&radiopacket, buf, sizeof(radiopacket));  // Copy received data into struct

        Serial.println("Data received:");
        // Serial.print("Countdown Time: "); Serial.println(radiopacket.countDown);
        // Serial.print("Hold Status: "); Serial.println(radiopacket.holdStatus);
        // Serial.print("Arm Status: "); Serial.println(radiopacket.armStatus);
      }
    }
  }
}