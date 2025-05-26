#include <BasicLinearAlgebra.h> 

// setting up matrices for kalman filter
using namespace BLA;

// prediction matrices

BLA::Matrix<3, 1> X = { // x is not technically a prediction only matrix, but whatevs
  0, // position or altitude
  0, // velocity
  0  // acceleration
}; // state vector

BLA::Matrix<3, 3> F; // represents prediction step/ in math terms it is called system matrix

BLA::Matrix<3, 3> P = { // also not just a prediction matrix
  1, 0, 0, // pp, pv, pa
  0, 1, 0, // vp, vv, va
  0, 0, 1 // ap, av, aa (i think)
}; // covariance matrix of our best estimate

BLA::Matrix<3, 1> B; // control matrix, can be omitted for simple systems with no external influence  
BLA::Matrix<1, 1> U; // control vector same as B but a vector instead of a matrix

BLA::Matrix<3, 3> Q = {
  0.00000003125, 0, 0,
  0, 0.0000125, 0,
  0, 0, 0.001
}; // covariance uncertainity

// update matrices
BLA::Matrix<3, 3> H = {
  1, 0, 0,
  0, 0, 0,
  0, 0, 1
}; // sensor matrix

BLA::Matrix<3, 1> Z; // sensor measurement vector 

BLA::Matrix<3, 3> R{
  0.01, 0, 0,
  0, 0.01, 0,
  0, 0, 0.01
}; // measurement uncertainity

BLA::Matrix<3, 3> K; // kalman gain

// prediction step

// time variables
uint32_t startTime;
uint32_t currentTime;
float dT;

bool firstreading = true;

void predict(float accel){
  currentTime = millis();
  dT = (currentTime - startTime) / 1000.0f;

  // defining some of our matrices, these have variables that were not previously defined so we're doing it here
  if (!firstreading)
  {
    F = {
      1, dT, (dT * dT)/2,
      0, 1, dT,
      0, 0, 1
    };

    // F = {
    //   1, 0, 0,
    //   0, 1, 0,
    //   0, 0, 1
    // };

    B = {
      (dT * dT)/2,
      dT,
      0
    };

    U = {accel};

    // actual prediction equations
    X = F * X + B * U;
    P = F * P * ~F + Q;

    startTime = currentTime;
  }
  firstreading = false;
}

// the update functions
void update(float alt, float ax){
  Z = {alt, 0, ax};

  K = P * ~H * Inverse(H * P *  ~H + R);

  // update our original estimates with sensor readings
  X = X + K * (Z - H * X);
  P = P - K * H * P;

  kalmanalt = X(0, 0); // filtered alt
  kalmanvelx = X(1, 0); // filtered vertical velocity 
  kalmanaxg = X(0, 2); // filtered vertical accel

  covariancealt = P(0, 0);
  covariancevel = P(0, 1);
  covarianceax = P(0, 2);
}
float kalalt2;
void update_AccelY(float alt, float ax){
  Z = {alt, 0, ax};

  K = P * ~H * Inverse(H * P *  ~H + R);

  // update our original estimates with sensor readings
  X = X + K * (Z - H * X);
  P = P - K * H * P;

  kalmanay = X(0, 2);
  kalmanvely = X(1, 0); // filtered vertical velocity
  covarianceay = P(0, 2);
}

void update_AccelZ(float alt, float ax){
  Z = {alt, 0, ax};

  K = P * ~H * Inverse(H * P *  ~H + R);

  // update our original estimates with sensor readings
  X = X + K * (Z - H * X);
  P = P - K * H * P;

  kalmanaz = X(0, 2);
  kalmanvelz = X(1, 0); // filtered vertical velocity
  covarianceaz = P(0, 2);
}

// Serial.print("/*");
  // Serial.print(rawax);
  // Serial.print(",");
  // Serial.print(raway);
  // Serial.print(",");
  // Serial.print(rawaz);
  // Serial.print(",");
  // Serial.print(kalmanax);
  // Serial.print(",");
  // Serial.print(kalmanay);
  // Serial.print(",");
  // Serial.print(kalmanaz);
  // Serial.print(",");
  // Serial.println(rawalt);
  // Serial.print(",");
  // Serial.print(kalmanalt);
  // Serial.print(",");
  // Serial.print(gx_deg);
  // Serial.print(",");
  // Serial.print(gy_deg);
  // Serial.print(",");
  // Serial.print(gz_deg);
  // Serial.print("*/");