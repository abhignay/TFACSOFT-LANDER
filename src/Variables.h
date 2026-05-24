#include "Arduino.h"

// accel vars
float rawaxb; // body frame basically raw
float rawaxg; // global frame is body frame + 9.81
float raway;
float rawaz;
float gax;
float gaxRaw;

float kalmanaxb; // body frame
float kalmanaxg; // global frame
float kalmanay;
float kalmanaz;

float kalmanvelx;  
float kalmanvely; 
float kalmanvelz; 
float displacement;

// gyro vars
float gx_rads;
float gy_rads;
float gz_rads;
float oriX;
float oriY;
float oriZ;

float gx_Bias;
float gy_Bias;
float gz_Bias;

// baro vars
float rawalt;
float prev_alt;
float pres;
float barotemp;
float temp_C;
float kalmanalt;

bool baro_DRDY;
bool baro_offsetflag = false;
float alt_offset;


// mag vars
float magx;
float magy;
float magz;

// gnss vars
float latitude;
float longitude;
byte gnssSiv;
float gnssAlt;
float gnssVelX;
float gnssVelY;
float gnssVelZ;
int gnssYear;
int gnssDay;
int gnssMinute;
int gnssHour;
int gnssSec;
int gnssMonth;
float pDOP;
int gnssFix;
float gnssPosUnc;
float gnssVelUnc;

// lidar variables
int16_t  lidarAlt;

// timing
float ontime; 
float flightTime;
int intontme;
int intFltTme;

float delT;
unsigned long currTime;
unsigned long prevTime;

float watchDogTimer;

uint32_t GCSms;
uint32_t dataMillis;
uint32_t OriMillis;
uint32_t altUpdateMillis = millis();
uint32_t initMS;


// telemetry radio 
int rfmRSSI;

// integrated data
float intvelx;
float intrawvelx;
float intrawvely;
float intrawvelz;

float inertposX;
float inertposY;
float inertposZ;

// misc
float imutemp;

int py1_state;
int py2_state;

float bVolt;

int gyroBiasedOnce = 0;

// servo
int servoStatus;
int servXpos;
int servXneg;
int servYpos;
int servYneg;

// esc stuff
int ESC_Throttle;

// ground control general
int commandState;

// covariance variables for testing
float covarianceax;
float covarianceay;
float covarianceaz;
float covariancealt;
float covariancevel;