#include "Arduino.h"

// accel vars
float rawax;
float raway;
float rawaz;
float gax;
float gaxRaw;

float kalmanax;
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
float gx_deg;
float gy_deg;
float gz_deg;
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

// vehicle controls
int liftoffSignal;
bool abortSignal = false;

// servo
int servoStatus = 0;
int XPserv_Pos = 0;
int XMserv_Pos = 0;
int YPserv_Pos = 0;
int YMserv_Pos = 0;

// esc stuff
int ESC_Throttle = 0;

// covariance variables for testing
float covarianceax;
float covarianceay;
float covarianceaz;
float covariancealt;
float covariancevel;

//pid
uint32_t lastPIDTime;
double Input, Output, Setpoint;
double p_ITerm, y_ITerm, r_ITerm;
double errSum, lastErr;
uint32_t SampleTime = 5; //20ms
double outMin, outMax;

// pid gains
float p_Kp_outer = 2.0;
float y_Kp_outer = 2.0;
float r_Kp_outer = 1.4;

float p_kp = 0.20, y_kp, r_kp;
float p_ki = 0.25, y_ki, r_ki;

float angleError;
float accPitchError;
uint32_t pidDelT;