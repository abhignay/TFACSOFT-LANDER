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
float  lidarAlt;
int16_t lidarFlux;
int16_t lidarTemp;
int16_t framelidarTemp;
float lastLidarAlt;
float lidarVel;
float lidarAltm;

bool lidarBiased = false;
float lidarOffset;
int16_t realLidarAlt;
uint32_t lidarSamplingTime;
uint16_t tfTick, lastTickeryTick;

uint32_t currlidarVelTime;
uint32_t prevlidarVelTime;
float lidarDelT;

// optical flow sensor variables
int32_t flowSumX, flowSumY = 0;
uint8_t flowQual = 0;
int16_t flowDX, flowDY;

float K_Flow = 0.0021f;
float SGN_FX = -1.0f;
float SGN_FY = 1.0f;
uint8_t Flow_Qual_Min = 70;
float Flow_LPF = 0.3f;

uint32_t flowFrames = 0, flowLastFramesUs = 0;

float gyroAngFX = 0, gyroAngFY = 0;

float flowVx = 0, flowVy = 0;
float flowPx = 0, flowPy = 0;
float flowH = 0;
bool flowOK = false;

// optical flow debuggers
int32_t logCx, logCy;
float logGAngX, logGAngY, logOptFlowDT;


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
uint32_t startupStartms = 0;
uint32_t takeOffStartMs = 0;
uint32_t descentStartMs = 0;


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

// vane command
float v1_command;
float v2_command;
float v3_command;
float v4_command;

// esc stuff
int U_ESCthrtl, L_ESCthrtl = 0;
int U_ESCPulse;
int L_ESCPulse;
float descentThrottle;

// covariance variables for testing
float covarianceax;
float covarianceay;
float covarianceaz;
float covariancealt;
float covariancevel;

//pid
uint32_t lastPIDTime;
uint32_t lastAltTime;
float p_setpoint = 0, y_setpoint = 0, r_setpoint = 0;
float pitchOutput, yawOutput, rollOutput;
float p_ITerm, y_ITerm, r_ITerm;
uint32_t SampleTime = 5; //20ms
double outMin, outMax;

// altitude controller
float alt_setpoint = 0.5; // 0.5 meters is our setpoint
float hoverAltOutput;
float alt_ITerm;
uint32_t altSampleTime = 10; //20ms
float altOutMin, altOutMax;
float throttleOutput = 68.0;

// pid gains
float p_Kp_outer = 2.0;
float y_Kp_outer = 2.0;
float r_Kp_outer = 1.4;
float alt_Kp_outer = 0.75;

float p_kp = 0.195, y_kp = 0.195, r_kp = 0.08, alt_kp = 5; // 0.035
float p_ki = 0.35, y_ki = 0.35, r_ki = 0.036, alt_ki = 3; // 0.041

float pitchErr, yawErr, rollErr, altErr, pitchErr_B, yawErr_B;
float p_rateErr, y_rateErr, r_rateErr, alt_rateErr;
uint32_t pidDelT;
uint32_t altDelT;

// position controller
bool POS_CTRL_ON = false; // allowing or not allowing position control

float pos_Kp_outer = 0.4f;
float pos_kp = 5.0f;
float pos_ki = 1.5f;

float posOutMax = 6.0f;
unsigned long posPIDsampleTime = 10;

unsigned long lastPostime = 0, posDelT = 0;
bool firstPosTerm = true, posGood = false;

float posX = 0, posY = 0, velWX = 0, velWY = 0;
float posX_setpoint = 0, posY_setpoint = 0;
float posX_rateErr = 0, posY_rateErr = 0;
float posX_ITerm = 0, posY_ITerm = 0;
float posX_Output = 0, posY_Output = 0;
float oriY_sp = 0, oriZ_sp = 0;

// tilt priority vane clamping
float yawTilt, pitchTilt, rollSpin;
bool spinClamped;
float sX, sY;