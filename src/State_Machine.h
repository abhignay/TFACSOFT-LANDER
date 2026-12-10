/* States :-
  State0 - INIT - Initialize and debias all sensors

  State1 - IDLE - Beep buzzer at tone + green light blinking. We are waiting for a GCS command to lift off the craft

  State2 - TAKEOFF - Raise the craft at 0.5m/s to the set altitude once reached switch to MOTOR_STARTUP

  State3 - MOTOR_STARTUP - Motor throttle at 40% for 3s then switch to HOVER

  State4 - HOVER - At our desired altitude, hold altitude, attitude and position
  
  State5 - ABORT - Cutoff motor, switch to landed. In the future if there is any anomaly during flight, the GCS operator will send an abort command from the 
  GCS, vehicle will ignore hover time and immediately descend and land

  State6 - END OF HOVER - New color blinks, lets us know hopper is 2s from ending hover.

  State7 - DESCENT  - after a set period of time, lower the craft to ground level

  State8 - LANDED - move all data from flash chip to sd card. yellow

  State9 - PARTY - cycle through an rgb with happy buzzer tones!
*/

// state machine
enum FlightState{
  INIT,
  IDLE,
  MOTOR_STARTUP,
  TAKEOFF,
  HOVER,
  ABORT,
  END_OF_HOVER,
  DESCENT,
  LANDED,
  PARTY
};

FlightState state = INIT; // by default the rocket will be in init to initialize (duh) the sensors

// state machine functions

// INIT state func
int initonce = 0;
void initialize(uint32_t millistime){
  if (initonce == 0){
    if (millistime > 15000){
      state = IDLE;
      initonce = 1;
    }     
  }
}

void zeroLaunchTime(){
  if (state == INIT or state == IDLE){
    flightTime = 0;
    intFltTme = 0;
  }
}

int py_low_once = 0;
void pyro_low(int pyro1, int pyro2){
  if (py_low_once == 0){
    digitalWrite(pyro1, LOW);
    digitalWrite(pyro2, LOW);
  }
  py_low_once = 1; // we only need to run this once
}

// IDLE state funcs
unsigned long launchtime;

void waitForLiftoff(int liftoffSig){
  if (liftoffSig == 5){ // check this
    state = MOTOR_STARTUP;
    launchtime = millis();

    Serial.println("Launch Commanded!");
    Serial.println("Proceeding to Takeoff...");
    Serial.println(); // dummy print
  }
}

// MOTOR_STARTUP state func
void startMotor(float fltTime){
  if (fltTime >= 2){
    state = TAKEOFF;
  }
}

// TAKEOFF state func
void hoveringAltReached(float altitude){
  if (altitude >= 75){
    state = HOVER;
  }
}

// HOVER state func
void switchToHoverEnd(float fltTime){
  if (fltTime >= 18){
    state = END_OF_HOVER;
  }
}

// END_OF_HOVER state func
void actualEndHover(float fltTime){
  if (fltTime > 20){
    state = DESCENT;
  }
}

// DESCENT state func

unsigned long landedtimecheck;

void landed_check(float lAlt){
  if (lAlt < 5){
    state = LANDED;
  }
}

/*No functions for landed because the only one is dumpData(); and that is in memory.h*/

// PARTY state func
void party_switch(){
  if (dataDumpflag == 1){
    state = PARTY;
  }
}

uint32_t offMillis;
int oneLoop = 0;
void offCamera(int py1, int py2){
  if (oneLoop == 0){
    digitalWrite(py1, LOW);
    digitalWrite(py2, LOW);
  }
    
  oneLoop = 5;
}

// ABORT state func
// void centerVanes(){ // center servos in case of an abort
//   ServoXPlus.write(centerXP);
//   ServoXMinus.write(centerXN);
//   ServoYPlus.write(centerYP);
//   ServoYMinus.write(centerYN);
// }

uint32_t timeOfAbort;
uint32_t abortTimer;
uint32_t altAbortstart;
bool altHigh = false;

uint32_t spinAbortStart;
bool extremeSpin = false;

// ABORT state func
void abortHover(float oriX, float oriY, float Altitude, float gyroDeg){ //pitch, yaw
  if (oriX > 35.0 || oriY > 35.0 || oriX < -35.0 || oriY < -35.0 || abortSignal == true){ // angle set to 45 degree
    state = ABORT;
    timeOfAbort = millis();
  }

  if (Altitude > 115){
    if (!altHigh){
      altHigh = true;
      altAbortstart = millis();
    }
    if (millis() - altAbortstart > 200){
      state = ABORT;
      timeOfAbort = millis();
    }
  }
  else{
    altHigh = false;
  }

  if (abs(gyroDeg) > 180){
    if (!extremeSpin){
      extremeSpin = true;
      spinAbortStart = millis();
    }
    if (millis() - spinAbortStart > 180){
      state = ABORT;
      timeOfAbort = millis();
    }
  }
  else{
      extremeSpin = false;
  }
}

// void abortMemoryHandler(){
//   abortTimer = millis() - timeOfAbort;

//   if (abortTimer < 4000){
//     dataLog(state);
//   }
//   else{
//     dumpData();
//     party_switch();
//   }

// }

void endAbort(){
  abortTimer = millis() - timeOfAbort;

  if (abortTimer > 4000){
    state = LANDED;
  }
}

void killThrottle(){
  U_ESCthrtl = 0; // set throttle to 0 in case of an abort
  L_ESCthrtl = 0;
}

// general functions

bool mainfiringStatus = false;
unsigned long mainFireTime;
int mainfired = 0;

void firePyro(int py2){
  if (mainfiringStatus == false && mainFireTime == 0)
  {
    //Fire pyro charge
    mainFireTime = millis();
    mainfiringStatus = true;
    digitalWrite(py2, HIGH);
  }

  if (mainfiringStatus == true && millis() - mainFireTime >= 1500)
  {
    //Stop pyro charge
    digitalWrite(py2, LOW);
    mainfiringStatus = false;
    mainfired = 1;
  }
}

void onCamera(int py1){
  digitalWrite(py1, HIGH);
}