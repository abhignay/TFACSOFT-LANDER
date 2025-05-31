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
  int countDown = 21;
  int holdStatus;
  int armStatus;
} radiopacket;

void recvPackets(){
  if (rf69.available()) {
    // Should be a message for us now
    uint8_t buf[RH_RF69_MAX_MESSAGE_LEN];
    uint8_t len = sizeof(buf);
    if (rf69.recv(buf, &len)) {
      if (len == sizeof(radiopacket)) {  // Ensure correct size
        memcpy(&radiopacket, buf, sizeof(radiopacket));  // Copy received data into struct

        Serial.println("Data received:");
        Serial.print("Countdown Time: "); Serial.println(radiopacket.countDown);
        Serial.print("Hold Status: "); Serial.println(radiopacket.holdStatus);
        Serial.print("Arm Status: "); Serial.println(radiopacket.armStatus);
      }
    }
  }
}