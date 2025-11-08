#include <Settings.h>

/* States :-
  State0 - INIT - Initialize and debias all sensors

  State1 - IDLE - Beep buzzer at tone + green light blinking. 
  We are waiting for the rocket to liftoff, we know that we have lifted off 
  if accel x reading filtered passes 2G.

  State2 - FLIGHT - Read data from Accel, Gyro, Baro, Mag after 
  it goes through a kalman filter and log it to flash chip at 50 hz. 
  Buzzer tone beeping + white color blinking. checks if motor has burned out

  State2 - POW_FLIGHT - Read data from Accel, Gyro, Baro, Mag after 
  it goes through a kalman filter and log it to flash chip at 50 hz. 
  Buzzer tone beeping + white color blinking. checks if motor has burned out

  State3 - COAST - Checks if apogee is reached, buzzer tone + cyan blue blinking led

  State4 - DESCENT  - if apogee is reached then deploy drogue, checks if altitude under 200m. blue flashing light + buzzer

  State5 - DEPLOYMAIN - if apogee = 200m (variable based on flight) then deploy main parachute, then switch to UNDER_200M

  State6 - UNDER_200M - higher data logging rate, checks if altitude under 5m switches to landed. orange led + buzzer

  State7 - LANDED - move all data from flash chip to sd card. yellow

  State8 - PARTY - cycle through an rgb with happy buzzer tones!
*/

// state machine
enum FlightState{
  INIT,
  IDLE,
  POW_FLIGHT,
  COAST,
  DESCENT,
  DEPLOYMAIN,
  UNDER_200M,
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
void launchdetect(float accG){
  if (accG > launchthresh){ // if we are accelerating above 2Gs for over 0.5 seconds then only we have launched 
    state = POW_FLIGHT;
    launchtime = millis();

    Serial.println("Launch Detected!");
    Serial.println("Now switching to powered flight...");
    Serial.println(); // dummy print
  }
}

// POW_FLIGHT state func
void motorBurnout(float acc){
  if (acc <= 1){
    state = COAST;
  }
}

// COAST state func
void apogee (float alt, float prev_alt){
  if (prev_alt - alt > descentthresh){
    state = DESCENT;
  }
}

// DESCENT state func
bool firingStatus = false;
unsigned long fireTime;

void depDrogue(int py1){
  if (firingStatus == false && fireTime == 0)
  {
    //Fire pyro charge
    fireTime = millis();
    firingStatus = true;
    digitalWrite(py1, HIGH);
  }

  if (firingStatus == true && millis() - fireTime >= fire_length)
  {
    //Stop pyro charge
    digitalWrite(py1, LOW);
    firingStatus = false;
  }
}

void checkForUnder200(float alt){ // basically just checking if our altitude is less than 200m
  if (alt <= 200){
    state = DEPLOYMAIN;
  }
}


//DEPLOYMAIN state funcs
bool mainfiringStatus = false;
unsigned long mainFireTime;
int mainfired = 0;

void depMain(int py2){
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

void isMainFired(){
  if (mainfired == 1){
    state = UNDER_200M;
  }
}


//UNDER_200M state funcs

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