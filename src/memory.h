#include <SD.h>
#include <SPI.h>
#include <SerialFlash.h>

// SD stuff
File file;

const int sd_cs = 21;
int dataDumpflag = 0;

// flash stuff
#define FILE_SIZE_4M 4194304
#define FILE_SIZE_512K 524288

SerialFlashFile flashFile; 

// defining interval durations
const uint32_t slowDataInterval = 2000;
const uint32_t fastDataInterval = 20;

// cs pin
const byte flash_cs = 10;

//char filename[16];
uint8_t isRecording = false;

struct flashDataType{

  // number of records because SerialFlash doesn't know when the file ends
  uint32_t dataNumber;

  // times
  float fltTime;
  float onTime;
  int state;

  //accelerometer
  float accx;
  float accy;
  float accz;
  float gax;
  float gaxkal;

  //gnss data
  float lat;
  float lon;
  int gnssSats;
  float gnssAltitude;
  float gnssVX;
  float gnssVY;
  float gnssVZ;
  float UTCYear;
  int UTCDay;
  int UTCMinute;
  int UTCHour;
  int UTCSec;
  int UTCMonth;
  float gnssVerticalAcc;
  float gnssSpeedAcc_ms;
  float PDOP;
  int gnssTypeFix;

  // gyro
  float gx;
  float gy;
  float gz;

  float orix;
  float oriy;
  float oriz;

  // lidar
  float lidaarALT;
  float lidaarVelocity;
  int16_t lidaarQuality;
  int16_t lidaarTemp;

  // filtered data
  float kalalt;

  float kalax;
  float kalay;
  float kalaz;

  // optical flow
  int flowFramess;
  int flowcx;
  int flowcy;
  float flowgyroX;
  float flowgyroY;
  float flowDelT;
  float flowQuality;
  float flowHeight;
  bool flowisItOK;
  float flowVELx;
  float flowVELy;
  float flowPosX;
  float flowPosY;

  // baro
  float rawalt;
  float pres;

  //temp
  float imutemp;
  float barotemp;
  float avgtemp;

  //mag
  float magx;
  float magy;
  float magz;

  //pyro
  int py1_fire;
  int py2_fire;

  // bat voltage
  float batteryVoltage;

  // pid

  // pitch
  float pitch_outerKP;
  float pitch_innerKP;
  float pitch_ITerm;
  float pitch_rateError;
  float pitch_rateError_body;
  float pitch_Output;

  // yaw
  float yaw_outerKP;
  float yaw_innerKP;
  float yaw_ITerm;
  float yaw_rateError;
  float yaw_rateError_body;
  float yaw_Output;

  // roll
  float roll_outerKP;
  float roll_innerKP;
  float roll_ITerm;
  float roll_rateError;
  float roll_Output;
  float roll_setPOINT;

  // altitude pid
  float alt_outerKP;
  float alt_Heighterror;
  float altitude_ITerm;
  float alt_rateError;
  float alt_OutputThrust;
  float alt_OutputThrotle;

  // XY position pid
  float pos_X;
  float pos_Y;
  float velWrld_X;
  float velWrld_Y;
  float pos_X_Iterm;
  float pos_Y_Iterm;
  float pos_X_out;
  float pos_Y_out;
  float oriY_setpoint;
  float oriZ_Setpoint;
  bool positionGood;

  // pid gen
  float pidSampleTime;
  float altPidSampleTimemilliSec;

  float spinX;
  float spinY;
  bool spinClampingState;

  // esc
  float UpperMotorThrottle;
  float LowerMotorThrottle;
  int UpperESCPulse;
  int LowerESCPulse;

  //servo
  float Pos_ServXP;
  float Pos_ServXM;
  float Pos_ServYP;
  float Pos_ServYM;

} flashData;

/*SD Functions*/
char filename[] = "FLT00.CSV"; //File name

void openFile(){
  for (uint8_t i = 0; i < 100; i++) { //The SD card can store up to 100 files
    filename[3] = i/10 + '0';
    filename[4] = i%10 + '0';

    if (! SD.exists(filename)) {
      file = SD.open(filename, O_CREAT | O_WRITE); //Only open a new file if it doesn't exist
      break;
    }
  }
}

void writeHeader() {
  // time
  //file.print("Data Number");
  file.print(F("On Time"));
  file.print(F(",Flight Time"));
  file.print(F(",State"));

  //accelerometer
  file.print(F(",Acc_x_mss"));
  file.print(F(",Acc_y_mss"));
  file.print(F(",Acc_z_mss"));
  file.print(F(",Acc_x_G"));
  file.print(F(",Kal_Acc_x_G"));

  // gyro
  file.print(F(",Gyro_x_dps"));
  file.print(F(",Gyro_y_dps"));
  file.print(F(",Gyro_z_dps"));

  file.print(F(",Ori_X_degree"));
  file.print(F(",Ori_Y_degree"));
  file.print(F(",Ori_Z_degree"));

  // lidar
  file.print(F(",LiDAR_Alt_m"));
  file.print(F(",LiDAR_Vel_ms"));
  file.print(F(",LiDAR_Data_Quality"));
  file.print(F(",LiDAR_Temp_Celcius"));

  // filtered data
  file.print(F(",Kal_Alt_m"));

  file.print(F(",Kal_Acc_x_mss"));
  file.print(F(",Kal_Acc_y_mss"));
  file.print(F(",Kal_Acc_z_mss"));

  // optical flow
  file.print(F(",Flow_Frames"));
  file.print(F(",Flow_Cx"));
  file.print(F(",Flow_Cy"));
  file.print(F(",Flow_GAngX_deg"));
  file.print(F(",Flow_GAngY_deg"));
  file.print(F(",Flow_dt_sec"));
  file.print(F(",Flow_Qual"));
  file.print(F(",Flow_H_meters"));
  file.print(F(",Flow_Ok"));
  file.print(F(",Flow_Vx_ms"));
  file.print(F(",Flow_Vy_ms"));
  file.print(F(",Flow_Px_m"));
  file.print(F(",Flow_Py_m"));

  //gnss data
  file.print(F(",Latitude"));
  file.print(F(",Longitude"));
  file.print(F(",GNSS_Sats"));
  file.print(F(",GNSS_Alt_m"));
  file.print(F(",GNSS_VelX_ms"));
  file.print(F(",GNSS_VelY_ms"));
  file.print(F(",GNSS_VelZ_ms"));
  file.print(F(",GNSS_Year_UTC"));
  file.print(F(",GNSS_Month_UTC"));
  file.print(F(",GNSS_Day_UTC"));
  file.print(F(",GNSS_Hour_UTC"));
  file.print(F(",GNSS_Minute_UTC"));
  file.print(F(",GNSS_Second_UTC"));
  file.print(F(",GNSS_Vert_Acc_m"));
  file.print(F(",GNSS_Vel_Acc_m_s"));
  file.print(F(",GNSS_pDOP"));
  file.print(F(",GNSS_Fix"));

  // baro
  file.print(F(",Baro_alt_m"));
  file.print(F(",Baro_Pres_kpa"));

  //temp
  file.print(F(",IMU_Temp_C"));
  file.print(F(",Baro_Temp_C"));
  file.print(F(",Temp_c"));

  //mag
  file.print(F(",Mag_X_gauss"));
  file.print(F(",Mag_Y_gauss"));
  file.print(F(",Mag_Z_gauss"));

  //pyro
  file.print(F(",Py1_Fire"));
  file.print(F(",Py2_Fire"));

  // bat
  file.print(F(",Battery_Voltage_V"));

  // pitch PID
  file.print(F(",Pitch_KP_Outer"));
  file.print(F(",Pitch_KP_Inner"));
  file.print(F(",Pitch_ITerm"));
  file.print(F(",Pitch_Rate_Error"));
  file.print(F(",Pitch_Rate_Error_Body"));
  file.print(F(",Pitch_Output"));

  // yaw PID
  file.print(F(",Yaw_KP_Outer"));
  file.print(F(",Yaw_KP_Inner"));
  file.print(F(",Yaw_ITerm"));
  file.print(F(",Yaw_Rate_Error"));
  file.print(F(",Yaw_Rate_Error_Body"));
  file.print(F(",Yaw_Output"));

  // roll PID
  file.print(F(",Roll_KP_Outer"));
  file.print(F(",Roll_KP_Inner"));
  file.print(F(",Roll_ITerm"));
  file.print(F(",Roll_Rate_Error"));
  file.print(F(",Roll_Output"));
  file.print(F(",Roll_Setpoint"));

  // altitude PID
  file.print(F(",Alt_KP_Outer"));
  file.print(F(",Alt_Error"));
  file.print(F(",Alt_ITerm"));
  file.print(F(",Alt_Rate_Error"));
  file.print(F(",Alt_Output_Thrust"));
  file.print(F(",Alt_Output_Throttle"));

  // position XY PID
  file.print(F(",Pos_Controller_X"));
  file.print(F(",Pos_Controller_Y"));
  file.print(F(",Pos_Controller_VelX"));
  file.print(F(",Pos_Controller_VelY"));
  file.print(F(",Pos_Controller_X_ITerm"));
  file.print(F(",Pos_Controller_Y_ITerm"));

  file.print(F(",Pos_Controller_X_Output"));
  file.print(F(",Pos_Controller_Y_Output"));
  file.print(F(",Pos_Controller_OriY_Sp"));
  file.print(F(",Pos_Controller_OriZ_Sp"));
  file.print(F(",Pos_Controller_Pos_Good"));

  // PID general
  file.print(F(",PID_Sample_Time_ms"));
  file.print(F(",Alt_PID_Sample_Time_ms"));

  file.print(F(",Spin_X"));
  file.print(F(",Spin_Y"));
  file.print(F(",Spin_Clamping_State"));

  // esc
  file.print(F(",Upper_ESC_Throttle_%"));
  file.print(F(",Lower_ESC_Throttle_%"));
  file.print(F(",Upper_ESC_Pulse"));
  file.print(F(",Lower_ESC_Pulse"));

  // servo
  file.print(F(",Pos_ServoX+"));
  file.print(F(",Pos_ServoX-"));
  file.print(F(",Pos_ServoY+"));
  file.print(F(",Pos_ServoY-"));

  file.println();
  file.flush();
}


void dumpData(){
  flashFile = SerialFlash.open( "dataFile.txt" );

  if (flashFile) {
    do {
      flashFile.read( (uint8_t *)&flashData, sizeof(flashData) );

      // library doesn't know where end of actual written data is so we have
      // to look for it ourselves!
      if ( flashData.dataNumber != 0xFFFFFFFF ) {
        // file.print(flashData.dataNumber);
        // file.print( "," );
        
        // times
        file.print( flashData.onTime );
        file.print( "," );
        file.print( flashData.fltTime );
        file.print( "," );
        file.print( flashData.state );
        file.print( "," );
        
        // accel
        file.print( flashData.accx );
        file.print( "," );
        file.print( flashData.accy );
        file.print( "," );
        file.print( flashData.accz );
        file.print( "," );
        file.print( flashData.gax );
        file.print( "," );
        file.print( flashData.gaxkal );
        file.print( "," );
        
        // gyro
        file.print( flashData.gx );
        file.print( "," );
        file.print( flashData.gy );
        file.print( "," );
        file.print( flashData.gz );        
        file.print( "," );
        
        // ori
        file.print( flashData.orix );
        file.print( "," );
        file.print( flashData.oriy );
        file.print( "," );
        file.print( flashData.oriz );        
        file.print( "," );
        
        // lidar
        file.print( flashData.lidaarALT );        
        file.print( "," );
        file.print( flashData.lidaarVelocity );        
        file.print( "," );
        file.print( flashData.lidaarQuality );        
        file.print( "," );
        file.print( flashData.lidaarTemp );        
        file.print( "," );

        // filtered data
        file.print( flashData.kalalt );
        file.print( "," );

        file.print( flashData.kalax );
        file.print( "," );
        file.print( flashData.kalay );
        file.print( "," );
        file.print( flashData.kalaz );
        file.print( "," );
        
        //optical flow
        file.print( flashData.flowFramess );
        file.print( "," );
        file.print( flashData.flowcx );
        file.print( "," );
        file.print( flashData.flowcy );
        file.print( "," );
        file.print( flashData.flowgyroX );
        file.print( "," );
        file.print( flashData.flowgyroY );
        file.print( "," );
        file.print( flashData.flowDelT );
        file.print( "," );
        file.print( flashData.flowQuality );
        file.print( "," );
        file.print( flashData.flowHeight );
        file.print( "," );
        file.print( flashData.flowisItOK );
        file.print( "," );
        file.print( flashData.flowVELx );
        file.print( "," );
        file.print( flashData.flowVELy );
        file.print( "," );
        file.print( flashData.flowPosX );
        file.print( "," );
        file.print( flashData.flowPosY );
        file.print( "," );

        //gnss data
        file.print( flashData.lat, 7 );
        file.print( "," );
        file.print( flashData.lon, 7) ;
        file.print( "," );
        file.print( flashData.gnssSats );
        file.print( "," );
        file.print( flashData.gnssAltitude );
        file.print( "," );
        file.print( flashData.gnssVX );
        file.print( "," );
        file.print( flashData.gnssVY );
        file.print( "," );
        file.print( flashData.gnssVZ );
        file.print( "," );
        file.print( flashData.UTCYear );
        file.print( "," );
        file.print( flashData.UTCMonth );
        file.print( "," );
        file.print( flashData.UTCDay );
        file.print( "," );
        file.print( flashData.UTCHour );
        file.print( "," );
        file.print( flashData.UTCMinute );
        file.print( "," );
        file.print( flashData.UTCSec );
        file.print( "," );
        file.print( flashData.gnssVerticalAcc );
        file.print( "," );
        file.print( flashData.gnssSpeedAcc_ms );
        file.print( "," );
        file.print( flashData.PDOP );
        file.print( "," );
        file.print( flashData.gnssTypeFix );
        file.print( "," );
        
        // baro
        file.print( flashData.rawalt );
        file.print( "," );
        file.print( flashData.pres );
        file.print( "," );
        
        //temp
        file.print( flashData.imutemp );
        file.print( "," );
        file.print( flashData.barotemp );
        file.print( "," );
        file.print( flashData.avgtemp );
        file.print( "," );
        
        // mag
        file.print( flashData.magx );
        file.print( "," );
        file.print( flashData.magy );
        file.print( "," );
        file.print( flashData.magz );
        file.print( "," );
        
        // pyro
        file.print( flashData.py1_fire );
        file.print( "," );
        file.print( flashData.py2_fire );
        file.print( "," );
        
        // bat Volt
        file.print( flashData.batteryVoltage );
        file.print( "," );

        // pitch PID
        file.print( flashData.pitch_outerKP );
        file.print( "," );
        file.print( flashData.pitch_innerKP );
        file.print( "," );
        file.print( flashData.pitch_ITerm );
        file.print( "," );
        file.print( flashData.pitch_rateError );
        file.print( "," );
        file.print( flashData.pitch_rateError_body );
        file.print( "," );
        file.print( flashData.pitch_Output );
        file.print( "," );
        
        // yaw PID
        file.print( flashData.yaw_outerKP );
        file.print( "," );
        file.print( flashData.yaw_innerKP );
        file.print( "," );
        file.print( flashData.yaw_ITerm );
        file.print( "," );
        file.print( flashData.yaw_rateError );
        file.print( "," );
        file.print( flashData.yaw_rateError_body );
        file.print( "," );
        file.print( flashData.yaw_Output );
        file.print( "," );
        
        // roll PID
        file.print( flashData.roll_outerKP );
        file.print( "," );
        file.print( flashData.roll_innerKP );
        file.print( "," );
        file.print( flashData.roll_ITerm );
        file.print( "," );
        file.print( flashData.roll_rateError );
        file.print( "," );
        file.print( flashData.roll_Output );
        file.print( "," );
        file.print( flashData.roll_setPOINT );
        file.print( "," );

        // altitude PID
        file.print( flashData.alt_outerKP );
        file.print( "," );
        file.print( flashData.alt_Heighterror );
        file.print( "," );
        file.print( flashData.altitude_ITerm );
        file.print( "," );
        file.print( flashData.alt_rateError );
        file.print( "," );
        file.print( flashData.alt_OutputThrust );
        file.print( "," );
        file.print( flashData.alt_OutputThrotle );
        file.print( "," );

        // position XY PID
        file.print( flashData.pos_X );
        file.print( "," );
        file.print( flashData.pos_Y );
        file.print( "," );
        file.print( flashData.velWrld_X );
        file.print( "," );
        file.print( flashData.velWrld_Y );
        file.print( "," );
        file.print( flashData.pos_X_Iterm );
        file.print( "," );
        file.print( flashData.pos_Y_Iterm );
        file.print( "," );
        file.print( flashData.pos_X_out );
        file.print( "," );
        file.print( flashData.pos_Y_out );
        file.print( "," );
        file.print( flashData.oriY_setpoint );
        file.print( "," );
        file.print( flashData.oriZ_Setpoint );
        file.print( "," );
        file.print( flashData.positionGood );
        file.print( "," );

        // general PID
        file.print( flashData.pidSampleTime );
        file.print( "," );
        file.print( flashData.altPidSampleTimemilliSec );
        file.print( "," );

        file.print( flashData.spinX );
        file.print( "," );
        file.print( flashData.spinY );
        file.print( "," );
        file.print( flashData.spinClampingState );
        file.print( "," );

        // esc
        file.print( flashData.UpperMotorThrottle );
        file.print( "," );
        file.print( flashData.LowerMotorThrottle );
        file.print( "," );
        file.print( flashData.UpperESCPulse );
        file.print( "," );
        file.print( flashData.LowerESCPulse );
        file.print( "," );

        // servo
        file.print( flashData.Pos_ServXP );
        file.print( "," );
        file.print( flashData.Pos_ServXM );
        file.print( "," );
        file.print( flashData.Pos_ServYP );
        file.print( "," );
        file.println( flashData.Pos_ServYM );

        
      }
    } while ( flashData.dataNumber != 0xFFFFFFFF );
    file.close();
    flashFile.close();
  }
  else {
    Serial.println(F("No more files."));
  }
  dataDumpflag = 1;
}

void openFlashFile(){
  SerialFlash.create( "dataFile.txt", FILE_SIZE_4M );
  flashFile = SerialFlash.open( "dataFile.txt" );
}

unsigned long slowmillis;
unsigned long fastmillis;

void updateFlashData(int state){
  flashData.dataNumber++;

  // times
  flashData.fltTime = flightTime;
  flashData.onTime = ontime;
  flashData.state = state;

  //accelerometer
  flashData.accx = rawax;
  flashData.accy = raway;
  flashData.accz = rawaz;
  flashData.gax = gaxRaw;
  flashData.gaxkal = gax;

  // gyro
  flashData.gx = gx_deg;
  flashData.gy = gy_deg;
  flashData.gz = gz_deg;

  // ori
  flashData.orix = oriX;
  flashData.oriy = oriY;
  flashData.oriz = oriZ;

  // lidar
  flashData.lidaarALT = lidarAltm;
  flashData.lidaarVelocity = lidarVel;
  flashData.lidaarQuality = lidarFlux;
  flashData.lidaarTemp = lidarTemp;

  // filtered data
  flashData.kalalt = kalmanalt;

  flashData.kalax = kalmanax;
  flashData.kalay = kalmanay;
  flashData.kalaz = kalmanaz;

  //optical flow
  flashData.flowFramess = flowFrames;
  flashData.flowcx = logCx;
  flashData.flowcy = logCy;
  flashData.flowgyroX = logGAngX;
  flashData.flowgyroY = logGAngY;
  flashData.flowDelT = logOptFlowDT;
  flashData.flowQuality = flowQual;
  flashData.flowHeight = flowH;
  flashData.flowisItOK = flowOK;
  flashData.flowVELx = flowVx;
  flashData.flowVELy = flowVy;
  flashData.flowPosX = flowPx;
  flashData.flowPosY = flowPy;

  //gnss data
  flashData.lat = latitude;
  flashData.lon = longitude;
  flashData.gnssSats = gnssSiv;
  flashData.gnssAltitude = gnssAlt;
  flashData.gnssVX = gnssVelX;
  flashData.gnssVY = gnssVelY;
  flashData.gnssVZ = gnssVelZ;
  flashData.UTCYear = gnssYear;
  flashData.UTCMonth = gnssMonth;
  flashData.UTCDay = gnssDay;
  flashData.UTCHour = gnssHour;
  flashData.UTCMinute = gnssMinute;
  flashData.UTCSec = gnssSec;
  flashData.gnssVerticalAcc = gnssPosUnc;
  flashData.gnssSpeedAcc_ms = gnssVelUnc;
  flashData.PDOP = pDOP;
  flashData.gnssTypeFix = gnssFix;

  // baro
  flashData.rawalt = rawalt;
  flashData.pres = pres;

  //temp
  flashData.imutemp = imutemp;
  flashData.barotemp = barotemp;
  flashData.avgtemp = temp_C;

  //mag
  flashData.magx = magx;
  flashData.magy = magy;
  flashData.magz = magz;

  //pyro
  flashData.py1_fire = py1_state;
  flashData.py2_fire = py2_state;

  // bat voltage
  flashData.batteryVoltage = bVolt;

  //pid
  
  // pitch
  flashData.pitch_outerKP = p_Kp_outer;
  flashData.pitch_innerKP = p_kp;
  flashData.pitch_ITerm = p_ITerm;
  flashData.pitch_rateError = p_rateErr;
  flashData.pitch_rateError_body = pitchErr_B;
  flashData.pitch_Output = pitchOutput;

  // yaw
  flashData.yaw_outerKP = y_Kp_outer;
  flashData.yaw_innerKP = y_kp;
  flashData.yaw_ITerm = y_ITerm;
  flashData.yaw_rateError = y_rateErr;
  flashData.yaw_rateError_body = yawErr_B;
  flashData.yaw_Output = yawOutput;

  //roll
  flashData.roll_outerKP = r_Kp_outer;
  flashData.roll_innerKP = r_kp;
  flashData.roll_ITerm = r_ITerm;
  flashData.roll_rateError = r_rateErr;
  flashData.roll_Output = rollOutput;
  flashData.roll_setPOINT = r_setpoint;

  // altitude
  flashData.alt_outerKP = alt_Kp_outer;
  flashData.alt_Heighterror = altErr;
  flashData.altitude_ITerm = alt_ITerm;
  flashData.alt_rateError = alt_rateErr;
  flashData.alt_OutputThrust = hoverAltOutput;
  flashData.alt_OutputThrotle = throttleOutput;

  // position XY
  flashData.pos_X = posX;
  flashData.pos_Y = posY;
  flashData.velWrld_X = velWX;
  flashData.velWrld_Y = velWY;
  flashData.pos_X_Iterm = posX_ITerm;
  flashData.pos_Y_Iterm = posY_ITerm;
  flashData.pos_X_out = posX_Output;
  flashData.pos_Y_out = posY_Output;
  flashData.oriY_setpoint = oriY_sp;
  flashData.oriZ_Setpoint = oriZ_sp;
  flashData.positionGood = posGood;

  // pid gen
  flashData.pidSampleTime = pidDelT;
  flashData.altPidSampleTimemilliSec = altSampleTime;

  flashData.spinX = sX;
  flashData.spinY = sY;
  flashData.spinClampingState = spinClamped;

  // esc
  flashData.UpperMotorThrottle = U_ESCthrtl;
  flashData.LowerMotorThrottle = L_ESCthrtl;
  flashData.UpperESCPulse = U_ESCPulse;
  flashData.LowerESCPulse = L_ESCPulse;

  // servo
  flashData.Pos_ServXP = XPserv_Pos;
  flashData.Pos_ServXM = XMserv_Pos;
  flashData.Pos_ServYP = YPserv_Pos;
  flashData.Pos_ServYM = YMserv_Pos;
}

void SlowDataLog(int State){
  if (millis() - slowmillis >= 450){
    slowmillis = millis();

    updateFlashData(State);
    flashFile.write( (uint8_t *)&flashData, sizeof(flashData) );

  }
}

void dataLog(int State){
  if (millis() - fastmillis >= 15){
    fastmillis = millis();

    updateFlashData(State);
    flashFile.write( (uint8_t *)&flashData, sizeof(flashData) );
  }
}

void fastDataLog(int State){
  if (millis() - fastmillis >= 10){
    fastmillis = millis();

    updateFlashData(State);
    flashFile.write( (uint8_t *)&flashData, sizeof(flashData) );
  }
}

int erasedOnce = 0;
void eraseFlash(){
  if (erasedOnce == 0){
    Serial.println(F("ERASING FLASH CHIP"));
    Serial.println("Approximate wait time is around 2 minutes more specifically 72 seconds :) ");
    SerialFlash.eraseAll();
  }
  erasedOnce = 1;
}

int FirstFlashErased = 0;
void EraseFlash(){
  if (FirstFlashErased == 0){
    Serial.println(F("ERASING FLASH CHIP"));
    Serial.println("Approximate wait time is around 2 minutes more specifically 72 seconds :) ");
    SerialFlash.eraseAll();
  }
  FirstFlashErased = 1;
}