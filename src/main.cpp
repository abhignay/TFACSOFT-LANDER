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

uint32_t servMillis;
void loop() 
{
  
  dataUpdate(); // creates and updates the data variables
  setESCThrottle(ESC_Throttle);


  sendGCSData(); // print data to serial monitor
  sendData();
  
  // Serial.print ("ITerm: ");
  // Serial.println(p_ITerm);
  // Serial.print ("ki: ");
  // Serial.println(p_ki);
  // Serial.print ("rate Err: ");
  // Serial.println(p_rateErr);
  // Serial.print ("del T: ");
  // Serial.println(pidDelT);
  // Serial.print ("gz deg: ");
  // Serial.println(gz_deg);
  // Serial.println(oriX);

  if (millis() - servMillis >= 20 && state != INIT){
    servMillis = millis();

    writeServoAngles();
  }
  
  //state machine
  if (state == ABORT){ // something has gone wrong :(
    led_abort(); 
    // centerVanes();
    killThrottle();
    zeroIntegrator();

    dumpData();
    party_switch();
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
    led_pad_idle(); 
    waitForLiftoff(liftoffSignal);
    servoStartup();
    zeroOri();
    // PID();
    zeroIntegrator();
    SlowDataLog(state);
    abortHover(oriY, oriZ);
    
  } 
  else if (state == TAKEOFF){ // in flight, logging data at 50 hertz, checks if computer has reached Apogee
    led_pow_flight();
    dataLog(state);
    ESCFlight();
    hoveringAltReached(lidarAlt);
    PID();
    abortHover(oriY, oriZ);
  }
  else if (state == HOVER){ // motor has burned out, now we are just coasting to apogee, data logged at 50 hertz
    led_coast();
    abortHover(oriY, oriZ);
    ESCFlight();
    PID();
    dataLog(state);
    hoverComplete(flightTime);
  }
  else if (state == DESCENT){ // we have reached apogee deploy drogue parachute
    led_descent();
    PID();
    dataLog(state); 
    ESCLand();
    landed_check(lidarAlt);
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