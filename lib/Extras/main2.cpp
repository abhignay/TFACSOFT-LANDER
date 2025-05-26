#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_SPIFlash.h>
#include <SdFat.h>


// defining flash chip, sd card and fat system 
#define flash_cs 10
#define spi_mode SPI

Adafruit_FlashTransport_SPI flashTransport(flash_cs, spi_mode);
Adafruit_SPIFlash flash(&flashTransport);

static const SPIFlash_Device_t my_flash_devices[] = {
  S25FL064L
};
const int flashDevices = 1;

FatFileSystem fatfs;
File myFile;

SdFat SD;

#define SD_CS_PIN 21
File myFile_SD;

// void writeHeader() {
//   file.print(F("Raw AX"));
//   file.print(F(",Raw AY"));
//   file.print(F(",Raw AZ"));
//   file.print(F(",Raw AX in G"));
//   file.print(F(",Raw Alt"));
//   file.print(F(",Raw Pres"));
//   file.print(F(",Temperature"));
//   file.print(F(",Kalman Alt"));
//   file.print(F(",Kalman AX"));
//   file.println();
// }

// void idk(){
//   file.print(0.01);
//   file.print(",");
//   file.print(862);
//   file.print(',');
//   file.print(-0.5);
//   file.println();
// }

void dataprint(){

}

void datawrite(){
  myFile = fatfs.open("testfile122345678.csv", FILE_WRITE);
  myFile.print(0.01);
  myFile.print(",");
  myFile.print(-9.81);
  myFile.print(",");
  myFile.print(153);
  myFile.println();
  myFile.close(); 
}

void setup() 
{
  // connecting to serial monitor and wire lib
  Serial.begin(9600);

  // starting memory devices
  flash.begin(my_flash_devices, flashDevices);
  fatfs.begin(&flash);

  //myFile = fatfs.open("testfile122.txt", FILE_WRITE);

  SD.begin(SD_CS_PIN);

  datawrite();
  //dataprint();
  // myFile.print(0.01);
  // myFile.close();
  
  Serial.println("File written and read");
  myFile_SD = SD.open("test2.csv", FILE_WRITE);

  myFile = fatfs.open("testfile122345678.csv");
  // while (myFile.available()) {
  //   file.write(myFile.read());
  // }
  // myFile.close();
  // myFile = fatfs.open("testfile.txt");
  while (myFile.available()) {
    myFile_SD.write(myFile.read());
  }
  myFile.close();
  //myFile_SD.print("hi");
  myFile_SD.close();

}

void loop() 
{

}