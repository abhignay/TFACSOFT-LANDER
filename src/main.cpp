// TFAC Fight Software version 0.6 for Electric Lander Vehicle
// Author - Abhigna Y

#include <Arduino.h>  
#include <Wire.h>
#include <Variables.h>
#include <Kalman.h>
#include <SPI.h>
#include <memory.h>
#include <LED.h>
#include <State_Machine.h>
#include <PWMServo.h>
#include <System.h>
#include <GNC.h>
#include <Sensors.h>
#include <Telemetry.h>


// declaring pyro pins
int pyro1 = 23; // 23
int pyro2 = 22; // 22


void setup() 
{
  // connecting to serial monitor and wire lib
  Serial.begin(9600);
  Wire.begin();

  beginSensors();

  // starting pyros
  pinMode (pyro1, OUTPUT);
  pinMode (pyro2, OUTPUT);

  // Telemetry Initialize
  rf69.init();
  rf69.setFrequency(RF69_FREQ);
  rf69.setTxPower(20, true);
  rf69.setEncryptionKey(enc_key);

  // starting memory devices
  // SD.begin(sd_cs);
  // SerialFlash.begin(flash_cs);

  // openFile();
  // openFlashFile();

  // writeHeader();

  // Servo Initialize
  /*numbered from left (start of the TVC label) to right  (end of FINS label) in ascending order*/
  ServoXPlus.attach(6); // 3
  ServoXMinus.attach(8); // 1
  ServoYPlus.attach(5); // 4
  ServoYMinus.attach(7); // 2

  centerServo();

  // esc init
  UpperESC.attach(3);
  LowerESC.attach(4);

  UpperESC.writeMicroseconds(1000);
  LowerESC.writeMicroseconds(1000);

  thisLoopMicros = lastOriUpdate = micros();
}

void dataUpdate(){
  currTime = millis();
  
  // get sensor data
  gnssData();
  getBaroData();
  getIMUData();
  // getMagData();
  getLiDarData();
  getOri(gx_rads, gy_rads, gz_rads);
  // getRFM69Data();
  batVoltage();

  // read servo angle
  readServoAngle();
  

  // timing
  initMS = millis();  

  ontime = (float) millis() / 1000.0;
  flightTime = ((millis() - launchtime) / 1000.0);

  intontme = int(ontime);
  intFltTme = int(flightTime);

  zeroLaunchTime();

  delT = (currTime - prevTime) / 1000.0;
 
  // pyro states
  py1_state = digitalRead(pyro1);
  py2_state = digitalRead(pyro2);

  // kalman filter

  if (state != INIT){
    // kalman filtered data
    predict(rawax); // rawax + 9.8

    update(rawalt, rawax); // updates our position velocity and acceleration (vertical on 'x' axis for TFAC)
    update_AccelY(rawalt, raway); // updates only acceleration on y axis
    update_AccelZ(rawalt, rawaz); // updates only acceleration on z axis
  }
  
  prevTime = currTime;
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

void loop() 
{

  dataUpdate(); // creates and updates the data variables
  setESCThrottle(ESC_Throttle);

  // sendGCSData(); // print data to serial monitor
  sendPackets(); // send data to ground station
  
  
  //state machine
  if (state == INIT){
    led_init();
    initialize(initMS);
    debiasBaro();
    debiasGyro();
    
    pyro_low(pyro1, pyro2);
    servoStartup();
  }
  else if (state == IDLE){ // waiting for launch 
    led_pad_idle(); 
    waitForLiftoff(liftoffSignal);
    servoStartup();
    // SlowDataLog(state);
  } 
  else if (state == TAKEOFF){ // in flight, logging data at 50 hertz, checks if computer has reached Apogee
    led_pow_flight();
    // dataLog(state);
    hoveringAltReached(lidarAlt);
  }
  else if (state == HOVER){ // motor has burned out, now we are just coasting to apogee, data logged at 50 hertz
    led_coast();
    abortHover(abortSignal);
    // dataLog(state);
    hoverComplete(flightTime);
  }
  else if (state == DESCENT){ // we have reached apogee deploy drogue parachute
    led_descent();
    // dataLog(state); 
    landed_check(lidarAlt);
  }
  else if (state == LANDED){ // we have landed transferring data from flash to micro sd
    led_landed();
    // dumpData();

    party_switch();
  }
  else if (state == PARTY){ // nothing to do flight is done happy buzzer tones and led
    led_party();
    eraseFlash();
    offCamera(pyro1, pyro2);
  }

}  