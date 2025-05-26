// int offsetflag = 0;
// void alt_offset(){
//   if (offsetflag == 0){
//     offsetalt = rawalt;
//   }

//}

// #include<MS5607.h>
// #include "BMI088.h"
// #include <BasicLinearAlgebra.h> 
// #include <SdFat.h>

// MS5607 P_Sens;

// #define sd_cs 21
// float kalmanalt;
// float kalmanvel;  

// // setting up matrices for kalman filter
// using namespace BLA;

// // prediction matrices

// BLA::Matrix<3, 1> X = { // x is not technically a prediction only matrix, but whatevs
//   0, // position or altitude
//   0, // velocity
//   9.81 // acceleration
// }; // state vector

// BLA::Matrix<3, 3> F; // represents prediction step/ in math terms it is called system matrix

// BLA::Matrix<3, 3> P = { // also not just a prediction matrix
//   1, 0, 0, // pp, pv, pa
//   0, 1, 0, // vp, vv, va
//   0, 0, 1 // ap, av, aa (i think)
// }; // covariance matrix of our best estimate

// BLA::Matrix<3, 1> B; // control matrix, can be omitted for simple systems with no external influence  
// BLA::Matrix<1, 1> U; // control vector same as B but a vector instead of a matrix

// BLA::Matrix<3, 3> Q = {
//   0.00000003125, 0, 0,
//   0, 0.001, 0,
//   0, 0, 0.001
// }; // covariance uncertainity

// // update matrices
// BLA::Matrix<3, 3> H = {
//   1, 0, 0,
//   0, 0, 0,
//   0, 0, 1
// }; // sensor matrix

// BLA::Matrix<3, 1> Z; // sensor measurement vector 

// BLA::Matrix<3, 3> R{
//   0.09, 0, 0,
//   0, 0.01, 0,
//   0, 0, 0.01
// }; // measurement uncertainity

// BLA::Matrix<3, 3> K; // kalman gain

// // prediction step

// // time variables
// uint32_t startTime = millis();
// uint32_t currentTime;
// float dT;

// void predict(float accel){
//   currentTime = millis();
//   dT = (currentTime - startTime) / 1000.0f;

//   // defining some of our matrices, these have variables that were not previously defined so we're doing it here
//   F = {
//     1, dT, (dT * dT)/2,
//     0, 1, dT,
//     0, 0, 1
//   };

//   // F = {
//   //   1, 0, 0,
//   //   0, 1, 0,
//   //   0, 0, 1
//   // };

//   B = {
//     (dT * dT)/2,
//     dT,
//     0
//   };

//   U = {accel};

//   // actual prediction equations
//   X = F * X + B * U;
//   P = F * P * ~F + Q;

//   startTime = currentTime;
// }

// // the update functions
// void updatemy(float alt, float ax){
//   Z = {alt, 0, ax};

//   K = P * ~H * Inverse(H * P *  ~H + R);

//   // update our original estimates with sensor readings
//   X = X + K * (Z - H * X);
//   P = P - K * H * P;

//   kalmanalt = X(0, 0); // filtered alt
//   kalmanvel = X(1, 0); // filtered vertical velocity 
// }

// Bmi088Accel accel(Wire,0x18);
// /* gyro object */
// Bmi088Gyro gyro(Wire,0x68);

// SdFat SD;
// File file;

// void writeHeader() {
//   file = SD.open("FLT12.csv", FILE_WRITE);

//   file.print(F("Raw Altitude"));
//   file.print(F(",Kalman Altitude"));
//   file.print(F(",Pressure"));
//   file.print(F(",Temperature"));
//   file.println();
//   file.close();
// }

// void setup(void){
//   Serial.begin(9600);
//   P_Sens.begin();
//   accel.begin();
//   gyro.begin();
//   SD.begin(sd_cs);
//   writeHeader();

// }
// float P_val,T_val,H_val, ax;
// unsigned long Slowdata_period; 
// const int SlowData_Interval = 100;
// void loop(void){
//   P_Sens.readDigitalValue();
//   accel.readSensor();
//   /* read the gyro */
//   gyro.readSensor();
//   ax = accel.getAccelX_mss();
//   T_val = P_Sens.getTemperature();
//   P_val = P_Sens.getPressure();
//   H_val = P_Sens.getAltitude();
//   predict(ax);
//   updatemy(H_val, ax);
  
//   file = SD.open("FLT12.csv", FILE_WRITE);
//   if (millis()- Slowdata_period >= SlowData_Interval){
//     Slowdata_period = millis();
//     file.print(H_val);
//     file.print(",");
//     file.print(kalmanalt);
//     file.print(",");
//     file.print(P_val);
//     file.print(",");
//     file.print(T_val);
//     file.println();
//     file.close();
//   }
//   file.close();
// }