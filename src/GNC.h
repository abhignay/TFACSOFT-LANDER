#include <Orientation.h>

/*--------------------------------------------------------------------------------------------DEFINITIONS---------------------------------------------------------------------------------------------------------*/
// ori timings
uint64_t thisLoopMicros = 0; // Stores microsecond timestamp for current loop
uint64_t lastOriUpdate = 0; // Stores microsecond timestamp for last time orientation updated

// PID timings
unsigned long lastPIDTime;
double Input, Output, Setpoint;
double ITerm, lastInput;
double errSum, lastErr;
int SampleTime = 20; //20ms
double outMin, outMax;

// pid gains
double Kp_outer = 2;
double kp, ki, kd;

/*------------------------------------------------------------------------------------------INITIALIZATION---------------------------------------------------------------------------------------------------------*/
Orientation ori; // Main orientation measurement
EulerAngles oriMeasure; // Quaternion converted to Euler Angles for maths etc.


void getOri(float gyroX, float gyroY, float gyroZ){
    thisLoopMicros = micros();
    float dtOri = (float)(thisLoopMicros - lastOriUpdate) / 1000000.; // Finds elapsed microseconds since last update, converts to float, and converts to seconds
    lastOriUpdate = thisLoopMicros; // We have updated, set the new timestamp
        
    ori.update(gyroZ, gyroY, gyroX, dtOri); // '* DEG_TO_RAD' after all gyro functions if they return degrees/sec
    oriMeasure = ori.toEuler();

    oriX = (oriMeasure.roll * RAD_TO_DEG); // roll
    oriY = (oriMeasure.pitch * RAD_TO_DEG); // pitch
    oriZ = (oriMeasure.yaw * RAD_TO_DEG); // yaw
}


// PID

void ComputePID(){
    unsigned long pidTimeNow = millis();

    int pidDelT = (pidTimeNow - lastPIDTime);

    if (pidDelT >= SampleTime){
        lastPIDTime = millis();

        double error = Setpoint - Input;
        ITerm += (ki * error);

        if (ITerm > outMax){
            ITerm = outMax;
        }
        else if (ITerm < outMax){
            ITerm = outMin;
        }

        double dErr = (error - lastErr);

        Output = (kp * error) + ITerm;
        
        if (Output > outMax){
            Output = outMax;
        }
        else if (Output < outMin){
            Output = outMin;
        }

        lastErr = error;
        lastPIDTime = pidTimeNow;
    }
}

void TunePID(double Kp, double Ki, double Kd){
    
    double SampleTimeInSec = ((double)SampleTime)/1000;
    kp = Kp;
    ki = Ki * SampleTimeInSec;
    kd = Kd/SampleTime;

}

void PID_SampleTime(int NewSampleTime){
    if (NewSampleTime > 0){
        double ratio = (double)NewSampleTime/(double)SampleTime;

        ki *= ratio;
        kd /= ratio;
        SampleTime = (unsigned long)NewSampleTime;
    }
    
}

void SetOutputLimits (double Min, double Max){
    if (Min > Max) return;
    outMin = Min;
    outMax = Max;

    if (Output > outMax) Output = outMax;
    else if (Output < outMin) Output = outMin;

    if (ITerm > outMax) ITerm = outMax;
    else if (ITerm <outMin) ITerm = outMin;
}