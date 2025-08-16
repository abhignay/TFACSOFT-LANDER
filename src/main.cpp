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
#include <Sensors.h>
#include <Telemetry.h>
#include <PWMServo.h>
#include <GNC.h>

// declaring pyro pins
int pyro1 = 22; // 22
int pyro2 = 23; // 23

// declaring servos
PWMServo ServoXPlus;
PWMServo ServoXMinus;
PWMServo ServoYPlus;
PWMServo ServoYMinus;


void setup() 
{
  // connecting to serial monitor and wire lib
  Serial.begin(9600);
  Wire.begin();

  beginSensors();

  // starting pyros
  pinMode (pyro1, OUTPUT);
  pinMode (pyro2, OUTPUT);

  // Servo Initialize
  ServoXPlus.attach(8);
  ServoXMinus.attach(7);
  ServoYPlus.attach(6);
  ServoYMinus.attach(5);

  // Telemetry Initialize
  rf69.init();
  rf69.setFrequency(RF69_FREQ);
  rf69.setTxPower(20, true);
  rf69.setEncryptionKey(enc_key);

  // starting memory devices
  SD.begin(sd_cs);
  SerialFlash.begin(flash_cs);

  openFile();
  openFlashFile();

  writeHeader();

  thisLoopMicros = lastOriUpdate = micros();
}

void dataUpdate(){
  currTime = millis();
  
  // get sensor data
  gnssData();
  getBaroData();
  getIMUData();
  getMagData();
  getLiDarData();
  getOri(gx_rads, gy_rads, gz_rads);
  getRFM69Data();
  

  // timing
  initMS = millis();  

  ontime = (float) millis() / 1000.0;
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
    predict(rawaxg);

    update(rawalt, rawaxg); // updates our position velocity and acceleration (vertical on 'x' axis for TFAC)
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
    Serial.print(rawaxb);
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
  
  if (millis() - dataMillis >= 20){
    dataMillis = millis();
    dataUpdate(); // creates and updates the data variables
  }

  // sendGCSData();
  // sendPackets();
  

  //state machine
  if (state == INIT){
    led_init();
    initialize(initMS);
    debiasBaro();
    // debiasGyro();
    pyro_low(pyro1, pyro2); 
    ori.zero();
  }
  else if (state == IDLE){ // waiting for launch 
    launchdetect(gaxRaw);
    led_pad_idle(); 
    printOri();
    SlowDataLog(state);
    // getOri(gx_rads, gy_rads, gz_rads);
  } 
  else if (state == POW_FLIGHT){ // in flight, logging data at 50 hertz, checks if computer has reached Apogee
    led_pow_flight();
    dataLog(state);
    motorBurnout(kalmanaxb);
  }
  else if (state == COAST){ // motor has burned out, now we are just coasting to apogee, data logged at 50 hertz
    led_coast();
    dataLog(state);
    apogee(kalmanalt, prev_alt);
  }
  else if (state == DESCENT){ // we have reached apogee deploy drogue parachute
    led_descent();
    dataLog(state); 
    depMain(pyro1);
    checkForUnder200(kalmanalt);
  }
  else if (state == DEPLOYMAIN){ // deploy main parachute, switch to UNDER_200M
    led_deploymain();
    depMain(pyro2);
    isMainFired();
  }
  else if (state == UNDER_200M){ // under 200m, check if altitude less than 5m
    led_under200m();
    landed_check(kalmanalt);
    fastDataLog(state);
  }
  else if (state == LANDED){ // we have landed transferring data from flash to micro sd
    led_landed();
    dumpData();

    party_switch();
  }
  else if (state == PARTY){ // nothing to do flight is done happy buzzer tones and led
    led_party();
    eraseFlash();
    offCamera(pyro1, pyro2);
  }

}  