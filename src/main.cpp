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
#include <Servo.h>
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

  // starting led and buzzer
  beginStateIndication();

  // starting memory devices
  SD.begin(sd_cs);
  SerialFlash.begin(flash_cs);

  openFile();
  openFlashFile();

  writeHeader();

  // I2C comms with pad beacon init
  PadBeacon.begin(Wire);

  // Servo Initialize
  /*numbered from left (start of the TVC label) to right  (end of FINS label) in ascending order*/
  ServoXPlus.attach(6); // 3
  ServoXMinus.attach(8); // 1
  ServoYPlus.attach(5); // 4
  ServoYMinus.attach(7); // 2

  centerServo();

  // esc init
  UpperESC.attach(3, 1000, 2000);
  LowerESC.attach(4, 1000, 2000);
  
  UpperESC.write(0);
  LowerESC.write(0);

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
  flowRead();
  flowVelocity();

  // read servo angle
  readServoAngle();
  readESCPulse();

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

void loop() 
{
  
  dataUpdate(); // creates and updates the data variables
  setESCThrottle(U_ESCthrtl, L_ESCthrtl);
  writeServoAngles();

  sendGCSData(); // print data to serial monitor
  sendData();
  
  //state machine
  if (state == ABORT){ // something has gone wrong :(
    led_abort(); 
    // centerVanes();
    killThrottle();
    zeroIntegrator();
    dataLog(state);
    endAbort();

  } 
  if (state == INIT){ // initialize TFAC
    led_init();
    initialize(initMS);

    debiasBaro();
    debiasGyro();
    zeroOri();

    pyro_low(pyro1, pyro2);
    servoStartup();
    zeroIntegrator();
  }
  else if (state == IDLE){ // waiting for launch 
    led_idle(); 
    waitForLiftoff(liftoffSignal);

    servoStartup();
    zeroOri();
    // controllers();
    zeroIntegrator();

    SlowDataLog(state);
    abortHover(oriY, oriZ, lidarAlt, gx_deg);
    
  }
  else if (state == MOTOR_STARTUP){ // in flight, logging data at 50 hertz, checks if computer has reached Apogee
    led_motorStartup();
    dataLog(state);
    ESCStartup(flightTime);
    startMotor(flightTime);
    attitudePID(true);
  } 
  else if (state == TAKEOFF){ // in flight, logging data at 50 hertz, checks if computer has reached Apogee
    led_takeoff();
    dataLog(state);
    ESCTakeOff(flightTime);
    resetRollIntegrator();
    hoveringAltReached(lidarAlt);
    controllers();
    abortHover(oriY, oriZ, lidarAlt, gx_deg);
  }
  else if (state == HOVER){ // motor has burned out, now we are just coasting to apogee, data logged at 50 hertz
    led_hover();
    abortHover(oriY, oriZ, lidarAlt, gx_deg);
    ESCFlight();
    controllers();
    dataLog(state);
    switchToHoverEnd(flightTime);
  }
  else if (state == END_OF_HOVER){ // motor has burned out, now we are just coasting to apogee, data logged at 50 hertz
    led_hoverEnd();
    abortHover(oriY, oriZ, lidarAlt, gx_deg);
    ESCFlight();
    controllers();
    dataLog(state);
    actualEndHover(flightTime);
  }
  else if (state == DESCENT){ // we have reached apogee deploy drogue parachute
    ESCLand(lidarAlt);
    led_descent();
    abortHover(oriY, oriZ, lidarAlt, gx_deg);
    controllers();
    dataLog(state); 
    landed_check(lidarAlt);
  }
  else if (state == LANDED){ // we have landed transferring data from flash to micro sd
    led_landed();
    ESCLanded();
    dumpData();

    party_switch();
  }
  else if (state == PARTY){ // nothing to do flight is done happy buzzer tones and led
    led_party();
    eraseFlash();
    offCamera(pyro1, pyro2);
  }

}  