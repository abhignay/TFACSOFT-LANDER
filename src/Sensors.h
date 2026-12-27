#include <SparkFun_u-blox_GNSS_Arduino_Library.h>
#include <BMI088.h>
#include <MS56XX.h>
#include <LIS3MDL.h>
#include <TFLI2C.h>

// declaring sensor objects
Bmi088Accel accel(Wire,0x18); // accel
Bmi088Gyro gyro(Wire,0x68);  //gyro
MS56XX MSXX(MS56XX_ADDR_LOW, MS5607); // baro
LIS3MDL mag;
SFE_UBLOX_GNSS gnss;
TFLI2C lidar;

// gnss funcs
void getGNSSData(UBX_NAV_PVT_data_t *ubxDataStruct)
{
  Serial.println(F("Hey! The NAV PVT callback has been called!"));
}

void gnssData(){
  //gnss variables
  gnss.checkUblox();
   if (gnss.packetUBXNAVPVT->automaticFlags.flags.bits.callbackCopyValid == true)
  {
    // But, we can manually clear the callback flag too. This will prevent the callback from being called!
    gnss.packetUBXNAVPVT->automaticFlags.flags.bits.callbackCopyValid = false; // Comment this line if you still want the callback to be called

    latitude = gnss.packetUBXNAVPVT->callbackData->lat; // Print the latitude
    latitude = latitude/10000000;
    longitude = gnss.packetUBXNAVPVT->callbackData->lon; // Print the longitude
    longitude = longitude/10000000;
    gnssSec = gnss.packetUBXNAVPVT->callbackData->sec;
    gnssSiv = gnss.packetUBXNAVPVT->callbackData->numSV;
    gnssAlt = gnss.packetUBXNAVPVT->callbackData->hMSL;
    gnssAlt = gnssAlt/1000;
    gnssVelX = gnss.packetUBXNAVPVT->callbackData->velN;
    gnssVelX = gnssVelX/1000;
    gnssVelY = gnss.packetUBXNAVPVT->callbackData->velE;
    gnssVelY = gnssVelY/1000;
    gnssVelZ = gnss.packetUBXNAVPVT->callbackData->velD;
    gnssVelZ = gnssVelZ/1000;
    gnssYear = gnss.packetUBXNAVPVT->callbackData->year;
    gnssMonth = gnss.packetUBXNAVPVT->callbackData->month;
    gnssDay = gnss.packetUBXNAVPVT->callbackData->day;
    gnssHour = gnss.packetUBXNAVPVT->callbackData->hour;
    gnssMinute = gnss.packetUBXNAVPVT->callbackData->min;
    pDOP = gnss.packetUBXNAVPVT->callbackData->pDOP;
    pDOP = pDOP / 100.0;
    gnssFix = gnss.packetUBXNAVPVT->callbackData->fixType;

    gnssPosUnc = gnss.packetUBXNAVPVT->callbackData->vAcc;
    gnssPosUnc = gnssPosUnc/1000;
    gnssVelUnc = gnss.packetUBXNAVPVT->callbackData->sAcc;
    gnssVelUnc = gnssVelUnc/1000;
  }
  gnss.checkCallbacks();
}


// imu interrupt flags
volatile bool accel_flag, gyro_flag;

void accel_drdy()
{
  accel_flag = true;
}

void gyro_drdy()
{
  gyro_flag = true;
}

// sensor begin
void beginSensors(){

  accel.begin();
  accel.setOdr(Bmi088Accel::ODR_100HZ_BW_19HZ);
  accel.pinModeInt1(Bmi088Accel::PUSH_PULL,Bmi088Accel::ACTIVE_HIGH);
  accel.mapDrdyInt1(true);

  gyro.begin();
  gyro.setOdr(Bmi088Gyro::ODR_100HZ_BW_12HZ);
  gyro.pinModeInt3(Bmi088Gyro::PUSH_PULL,Bmi088Gyro::ACTIVE_HIGH);
  gyro.mapDrdyInt3(true);

  pinMode(9,INPUT);
  attachInterrupt(9,accel_drdy,RISING);
  pinMode(16,INPUT);
  attachInterrupt(16,gyro_drdy,RISING); 

  MSXX.begin();
  MSXX.configBaro(BARO_PRESS_D1_OSR_4096, BARO_TEMP_D2_OSR_4096);
  // mag.init();
  // mag.enableDefault();

  // starting GNSS
  gnss.begin();
  gnss.setI2COutput(COM_TYPE_UBX); //Set the I2C port to output UBX only (turn off NMEA noise)
  gnss.saveConfigSelective(VAL_CFG_SUBSEC_IOPORT); //Save (only) the communications port settings to flash and BBR
  gnss.setNavigationFrequency(4); //Produce four readings per second, 4Hz
  gnss.setAutoPVTcallbackPtr(&getGNSSData); // Enable automatic NAV PVT messages with callback to printPVTdata

  // make i2c faster
  Wire.setClock(400000);

  // start reading optical flow 
  Serial1.begin(19200);
}


// baro functions

void debiasBaro(){
  initMS = millis();
  if (!baro_offsetflag){
    if (initMS > 10000){
      alt_offset += rawalt;
      baro_offsetflag = true;
    }
  }
}


void getBaroData(){
  baro_DRDY = MSXX.doBaro(true);

  if (baro_DRDY){
    // baro variables
    pres = MSXX.pressure; // pascals
    barotemp = MSXX.temperature; // celsius
    rawalt = MSXX.altitude - alt_offset; // meters above sea level
  }

  temp_C = (barotemp + imutemp) /2; // average of temperature between the temp sensors onboard

  // previous altitude for apogee detection
  if(millis() - altUpdateMillis >= 1500){
    altUpdateMillis = millis();
    prev_alt = kalmanalt;
  }
}


//imu functions
uint32_t imuTimeNow = micros();
uint32_t lastIMUtime = imuTimeNow;
float imuDt;
void getIMUData(){
  imuTimeNow = micros();

  imuDt = (imuTimeNow - lastIMUtime) / 1e6f;

  // only read data when data ready
  if (accel_flag && gyro_flag) {
    accel_flag = false;
    gyro_flag = false;

    // reading data from sensors
    accel.readSensor();
    gyro.readSensor();

    // mss = meters per second squared
    rawax = accel.getAccelX_mss();
    raway = accel.getAccelY_mss();
    rawaz = accel.getAccelZ_mss(); 

    gax = kalmanax / 9.807; // vertical acceleration in G
    gaxRaw = rawax / 9.807; // vertical acceleration in G

    // gyro variables
    gx_rads = gyro.getGyroX_rads(); // roll
    gy_rads = gyro.getGyroY_rads(); // pitch
    gz_rads = gyro.getGyroZ_rads(); // yaw

    gx_deg = gyro.getGyroX_rads() * RAD_TO_DEG; // roll
    gy_deg = gyro.getGyroY_rads() * RAD_TO_DEG; // pitch
    gz_deg = gyro.getGyroZ_rads() * RAD_TO_DEG; // yaw

    imutemp = accel.getTemperature_C(); // celsius, join the club 'merica

    gyroAngFX += gz_deg * imuDt;
    gyroAngFY += gy_deg * imuDt;

    lastIMUtime = imuTimeNow;
  }
}

void debiasGyro(){
  if (ontime >= 10000){
    if (gyroBiasedOnce != 1){
      for (int x = 0; x < 6001; x++){
        gx_Bias = gx_Bias + gx_rads;
        gy_Bias = gy_Bias + gy_rads;
        gz_Bias = gz_Bias + gz_rads;
      }

      gx_Bias = gx_Bias / 6000;
      gy_Bias = gy_Bias / 6000;
      gz_Bias = gz_Bias / 6000;

      gyroBiasedOnce = 1;
    }
  }
}

void zeroOri(){
  ori.zero();
}

// mag functions

void getMagData(){

  mag.read();

  // mag variables
  magx = mag.m.x;
  magy = mag.m.y;
  magz = mag.m.z;

}

// lidar functions
int16_t  tfAddr = TFL_DEF_ADR;

void getlidarVelocity(){
  currlidarVelTime = micros();
  

  lidarDelT = (currlidarVelTime - prevlidarVelTime)/1000000.0f;

  if (lidarDelT <= 0.0f || lidarDelT > 0.2f){    
    
    lastLidarAlt = lidarAltm;
    prevlidarVelTime = currlidarVelTime;
  }

  // getting vel
  lidarVel = (lidarAltm - lastLidarAlt)/lidarDelT;
}

void getLiDarData(){
  if (millis() - lidarSamplingTime >= 5){
    lidarSamplingTime = millis();

    lidar.getData(realLidarAlt, lidarFlux, framelidarTemp, tfAddr);
    lidar.Get_Time(tfTick, tfAddr);

    if (tfTick == lastTickeryTick) return;
    lastTickeryTick = tfTick;

    if (lidarFlux != -1){
      lidarAlt = realLidarAlt;
      lidarAlt -= lidarOffset;
      lidarAltm = lidarAlt / 100.0f;

    }

    lidarTemp = int16_t(framelidarTemp/100);

    getlidarVelocity();
  }
}

void debiasLiDar(){
  if (!lidarBiased){
    int lidarAltSum = 0;
    for (int i = 0; i < 100; i++){
      lidar.getData(realLidarAlt, tfAddr);
      lidarAltSum = lidarAltSum + realLidarAlt;
    }
    lidarOffset = (lidarAltSum);
    lidarBiased = true;
  }

}

// optical flow sensor functions

void flowRead(){

  while (Serial1.available() >= 9) {
    if (Serial1.read() != 0xFE) continue;
    if (Serial1.read() != 0x04) continue;

    uint8_t buf[6]; // x_l, x_h, y_l, y_h, checksum, quality
    Serial1.readBytes(buf, 6);
    uint8_t footer = Serial1.read();
    if (footer != 0xAA) continue;


    // verifying checksum
    uint8_t sum = buf[0] + buf[1] + buf[2] + buf[3];
    if (sum != buf[4]) continue;

    flowSumX += (int16_t)((buf[1] << 8) | buf[0]);
    flowSumY += (int16_t)((buf[3] << 8) | buf[2]); 

    flowQual = buf[5];

    flowFrames++;
    flowLastFramesUs = micros();
  }
}

void flowVelocity(){
  // check for data integrity
  static uint32_t lastFrames = 0;
  if (flowFrames == lastFrames) return;   // no new data: keep the old velocity, keep collecting
  lastFrames = flowFrames;

  // timing
  static uint32_t lastUs = micros();
  uint32_t currUs = micros();
  float dt = (currUs  - lastUs) * 1e-6f;
  lastUs = currUs;

  int32_t cx  = flowSumX, cy = flowSumY;
  flowSumX = 0;
  flowSumY = 0;

  float gAngX = gyroAngFX, gAngY = gyroAngFY;   // take this window's gyro angle
  gyroAngFX = 0;  gyroAngFY = 0;                // reset, same moment as the counts

  float tilt = radians(max(fabs(oriY), fabs(oriZ)));
  flowH = lidarAltm * cosf(tilt);

  logCx = cx;  logCy = cy;
  logGAngX = gAngX;  logGAngY = gAngY;
  logOptFlowDT = dt;

  if (dt <= 0.0f || dt > 0.1f) return;

  float angX = cx * K_Flow - SGN_FX * radians(gAngX);
  float angY = cy * K_Flow - SGN_FY * radians(gAngY);

  flowOK = (flowQual >= Flow_Qual_Min) && (flowH > 0.2f);
  if (!flowOK) return;

  float dX = angX * flowH;
  float dY = angY * flowH;

  flowVx += Flow_LPF * (dX / dt - flowVx);
  flowVy += Flow_LPF * (dY / dt - flowVy);

  flowPx += dX;
  flowPy += dY;
}

// rfm69 functions
// void getRFM69Data(){
//   rfmRSSI = rf69.lastRssi();
// }


// get battery voltage
void batVoltage(){
  bVolt = analogRead(14) * (3.3/1023) * ((86600.0 + 30100.0)/30100.0); // 14 is the battery pin
}


// data output

void sendGCSData(){
  if (millis() - GCSms >= 200){
    GCSms = millis();

    Serial.print(rawax);
    Serial.print(", ");
    Serial.print(raway);
    Serial.print(", ");
    Serial.print(rawaz);
    Serial.print(", ");
    Serial.print(gx_deg);
    Serial.print(", ");
    Serial.print(gy_deg);
    Serial.print(", ");
    Serial.print(gz_deg);
    Serial.print(", ");
    Serial.print(lidarVel);
    Serial.print(", ");
    Serial.print(kalmanvely);
    Serial.print(", ");
    Serial.print(kalmanvelz);
    Serial.print(", ");
    Serial.print(oriX);
    Serial.print(", ");
    Serial.print(oriY);
    Serial.print(", ");
    Serial.print(oriZ);
    Serial.print(", ");
    Serial.print(lidarAltm);
    Serial.print(", ");

    Serial.print(gnssFix);
    Serial.print(", ");
    Serial.print(gnssSiv);
    Serial.print(", ");
    Serial.print(gnssPosUnc);
    Serial.print(", ");
    Serial.print(gnssVelUnc);
    Serial.print(", ");

    Serial.print(rawalt);
    Serial.print(", ");
    Serial.print(pres);
    Serial.print(", ");
    Serial.print(temp_C);
    Serial.print(", ");
    Serial.print(lidarAlt);
    Serial.print(", ");

    Serial.print(py1_state);
    Serial.print(", ");
    Serial.print(py2_state);
    Serial.print(", ");

    Serial.print(ontime);
    Serial.print(", ");
    Serial.print(flightTime);
    Serial.print(", ");

    Serial.print(XPserv_Pos);
    Serial.print(", ");
    Serial.print(YPserv_Pos);
    Serial.print(", ");
    Serial.print(XMserv_Pos);
    Serial.print(", ");
    Serial.print(YMserv_Pos);
    Serial.print(", ");
    Serial.print(servoStatus);
    Serial.print(", ");

    Serial.print(U_ESCthrtl);
    Serial.print(", ");

    Serial.print(rfmRSSI);
    Serial.print(", ");
    Serial.print(state);
    Serial.print(", ");
    Serial.print(bVolt);
    Serial.print(", ");
    Serial.print(gnssVelZ);
    Serial.print(", ");
    Serial.print(gnssAlt);
    Serial.print(", ");
    Serial.print(0.2);
    Serial.print(", ");
    Serial.println(5);


    // Serial.print(state);
    // Serial.print(", ");
    // Serial.print(watchDogTimer);
    // Serial.print(", ");
    // Serial.print(intontme);
    // Serial.print(", ");
    // Serial.print(intFltTme);
    // Serial.print(", ");
    // Serial.print(0);
    // Serial.print(", ");
    // Serial.print(rfmRSSI);
    // Serial.print(", ");
    
    // Serial.print(", ");
    // Serial.print(ESC_Throttle);
    // Serial.print(", ");
    // Serial.print(servoStatus);
    // Serial.print(", ");
    // Serial.print(servXpos);
    // Serial.print(", ");
    // Serial.print(servYpos);
    // Serial.print(", ");
    // Serial.print(servXneg);
    // Serial.print(", ");
    // Serial.println(servYneg);
  }
}

void printOri(){
  
  if (millis() - OriMillis >= 40){
    OriMillis = millis();
  
    Serial.print("/*");
    Serial.print(gx_rads);
    Serial.print(",");
    Serial.print(gy_rads);
    Serial.print(",");
    Serial.print(gz_rads);
    Serial.print(",");
    Serial.print(oriX);
    Serial.print(",");
    Serial.print(oriY);
    Serial.print(",");
    Serial.print(oriZ);
    Serial.print(",");
    Serial.print(rawax);
    Serial.print(",");
    Serial.print(raway);
    Serial.print(",");
    Serial.print(rawaz);
    Serial.println("*/");

    // ServoX.write(oriX+90);
    // ServoY.write(oriY+90);


    // Serial.print("/*");
    // Serial.print(rawalt);
    // Serial.print(",");
    // Serial.print(kalmanalt);
    // Serial.print(",");
    // Serial.print(displacement);
    // Serial.println("*/");
  }

}