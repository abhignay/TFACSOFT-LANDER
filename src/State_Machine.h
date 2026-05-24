#include <Settings.h>

/* States :-
  State0 - INIT - Initialize and debias all sensors

  State1 - IDLE - Beep buzzer at tone + green light blinking. We are waiting for a GCS command to lift off the craft

  State2 - TAKEOFF - Raise the craft at 1m/s to the set altitude
  once reached switch to HOVER

  State3 - HOVER - At our desired altitude, hold altitude, attitude and position
  
  State4 - ABORT - If there is any anomaly during flight, the GCS operator will send an abort command from the GCS,
  vehicle will ignore hover time and immediately descend and land

  State5 - DESCENT  - after a set period of time, lower the craft to ground level

  State6 - LANDED - move all data from flash chip to sd card. yellow

  State7 - PARTY - cycle through an rgb with happy buzzer tones!
*/

// state machine
enum FlightState{
  INIT,
  IDLE,
  TAKEOFF,
  HOVER,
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

void waitForLiftoff(float liftoffSig){
  if (liftoffSig == 0.45){ // check this
    state = TAKEOFF;
    launchtime = millis();

    Serial.println("Launch Commanded!");
    Serial.println("Proceeding to Takeoff...");
    Serial.println(); // dummy print
  }
}

// TAKEOFF state func
void hoveringAltReached(float altitude){
  if (altitude >= 1){
    state = HOVER;
  }
}

// HOVER state func
void hoverComplete(float fltTime){
  if (fltTime > 30){
    state = DESCENT;
  }
}

// ABORT state func
void abortHover(int abortCommand){
  if (abortCommand == 0xAF){
    state = DESCENT;
  }
}

// DESCENT state func

unsigned long landedtimecheck;

void landed_check(float kalmanalt){
  if (kalmanalt < landedthresh){ 

    landedtimecheck = millis();
    while(millis() < landedtimecheck + 5000){
      //wait approx 5000 ms
    }

    if (kalmanalt < landedthresh){
      state = LANDED;
    }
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
  if (millis() - offMillis >= 5000){
    offMillis = millis();
    oneLoop = oneLoop + 1;
    if (oneLoop == 2){
      digitalWrite(py1, LOW);
      digitalWrite(py2, LOW);
    }
  }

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

  if (mainfiringStatus == true && millis() - mainFireTime >= fire_length)
  {
    //Stop pyro charge
    digitalWrite(py2, LOW);
    mainfiringStatus = false;
    mainfired = 1;
  }
}
