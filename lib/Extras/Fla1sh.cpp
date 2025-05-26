#include <SerialFlash.h>
#include "BMI088.h"
#include <MS56XX.h>
#include <Arduino.h>

#define FILE_SIZE_512K 524288L
#define FILE_SIZE_1M   1048576L

SerialFlashFile file;

// sampling interval in milliseconds - seems to work at 10 milliseconds
const uint32_t sampleInterval = 10;

const byte PIN_FLASH_CS = 10; // Change this to match the Chip Select pin on your board

// edit this structure to hold one set of parameters you want to log
struct oneRecordType {
  uint32_t recordNumber;
  uint32_t timeStamp;
  float temperature;
  float pressure;
  float acceleration;
} oneRecord;

// use this array to create a filename
char filename[16];

uint8_t dumpFileNumber = 1;

// recording flag
uint8_t isRecording = false;

uint32_t prevMillis, currentMillis = 0;

// declaring sensor objects
Bmi088Accel accel(Wire,0x18); // accel
Bmi088Gyro gyro(Wire,0x68);  //gyro
MS56XX baro(MS56XX_ADDR_LOW, MS5607);; // baro


// used purely for fake data generation
float fakeTemperature;
float fakePressure;
float fakeAcceleration;

// generate a CSV formatted output of one flights worth of recordings
void dumpOneRecording() {
  Serial.println(F("\nDUMP ONE RECORDING"));

  sprintf( filename, "flt%02d.bin", dumpFileNumber );
  file = SerialFlash.open( filename );

  if (file) {
    Serial.print( F("Contents of file: ") );
    Serial.println( filename );
    
    // print out the headings
    Serial.println(F("Rec Num,Timestamp,Temp,Press,Accel"));
    
    do {
      file.read( (uint8_t *)&oneRecord, sizeof(oneRecord) );

      // library doesn't know where end of actual written data is so we have
      // to look for it ourselves!
      if ( oneRecord.recordNumber != 0xFFFFFFFF ) {
        Serial.print( oneRecord.recordNumber );
        Serial.print( "," );
        Serial.print( oneRecord.timeStamp );
        Serial.print( "," );
        Serial.print( oneRecord.temperature );
        Serial.print( "," );
        Serial.print( oneRecord.pressure );
        Serial.print( "," );
        Serial.println( oneRecord.acceleration );
      }
    } while ( oneRecord.recordNumber != 0xFFFFFFFF );
    file.close();
  }
  else {
    Serial.println(F("No more files."));
  }
}


// Scans the flash chip to determine the next filename to use.
uint8_t getNextFlashFilename() {
  uint8_t fn=0;

  do {
    // create the filename and see if it exists
    sprintf( filename, "flt%02d.bin", ++fn );
    Serial.println( filename );
  } while ( (SerialFlash.exists( filename )) && (fn<10) );
  
  Serial.println( fn );
  return fn;
}


float getFakeTemperature() {
    baro.doBaro(true);
    fakeTemperature = baro.temperature;
    return fakeTemperature;
}

float getFakePressure() {
    baro.doBaro(true);
    fakePressure = baro.pressure;
    return fakePressure;
}

float getFakeAcceleration() {
    accel.readSensor();
    fakeAcceleration = accel.getAccelX_mss() + 9.80;
    return fakeAcceleration;
}

void logdata(){
  // grab the latest elapsed time
  currentMillis = millis();

  // are we recording?
  if (isRecording == true) {
    // is it time for another sample?
    if ( currentMillis - prevMillis > sampleInterval ) {
      prevMillis = currentMillis;

      // prepare the record for writing to the flash chip
      // read in the data from your real sensors here!!!!
      oneRecord.recordNumber++;
      oneRecord.timeStamp = currentMillis;
      oneRecord.temperature = getFakeTemperature();
      oneRecord.pressure = getFakePressure();
      oneRecord.acceleration = getFakeAcceleration();

      // write the record to the flash chip
      file.write( (uint8_t *)&oneRecord, sizeof(oneRecord) );
    }
  }
}

void setup() {
  Serial.begin(9600);

  accel.begin();
  gyro.begin();
  baro.begin();

  if (!SerialFlash.begin( PIN_FLASH_CS )) {
    Serial.println(F("SPI Flash not detected. Check wiring. Maybe you need to pull up WP/IO2 and HOLD/IO3? Freezing..."));
    while (1);
  }
  
  // how do we know that there is a filesystem on the chip?
  // there doesn't seem to be anything obvious in the library!
  if ( !SerialFlash.exists( "dummy.txt" )) {
    Serial.println(F("Flash doesn't appear to hold a file system - may need erasing first."));
  }
  else {
    Serial.println(F("Files currently in flash:"));
    SerialFlash.opendir();
  }
  for (int i = 0; i < 5; i++){
    logdata();
  }
  dumpOneRecording();
}



void loop() {

}