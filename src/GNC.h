#include <Orientation.h>

/*--------------------------------------------------------------------------------------------DEFINITIONS---------------------------------------------------------------------------------------------------------*/
// ori timings
uint64_t thisLoopMicros = 0; // Stores microsecond timestamp for current loop
uint64_t lastOriUpdate = 0; // Stores microsecond timestamp for last time orientation updated

// PID timings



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

void PID_SampleTime(int NewSampleTime){
    if (NewSampleTime > 0){
        double ratio = (double)NewSampleTime/(double)SampleTime;

        p_ki *= ratio;
        SampleTime = (unsigned long)NewSampleTime;
    }
    
}

void SetOutputLimits (double Min, double Max){
    if (Min > Max) return;
    outMin = Min;
    outMax = Max;

    if (Output > outMax) Output = outMax;
    else if (Output < outMin) Output = outMin;

    if (p_ITerm > outMax) p_ITerm = outMax;
    else if (p_ITerm <outMin) p_ITerm = outMin;
}

// general PID

void zeroIntegrator(){
    p_ITerm = 0;
    y_ITerm = 0;
    r_ITerm = 0;
}


bool firsttry = true;
void pitchPID(){
    unsigned long pidTimeNow = millis();
    pidDelT = (pidTimeNow - lastPIDTime);

    SetOutputLimits(-45, 45);
    
    if (pidDelT >= SampleTime){
        // lastPIDTime = millis();

        angleError = 0 - oriZ;
        Setpoint = 2 * angleError;
        
        accPitchError = Setpoint - gz_deg;
        p_ITerm += (p_ki * accPitchError * (pidDelT/1000));

        if (p_ITerm > outMax){
            p_ITerm = outMax;
        }
        else if (p_ITerm < outMin){
            p_ITerm = outMin;
        }

        Output = (p_kp * accPitchError) + p_ITerm;
        
        if (Output > outMax){
            Output = outMax;
        }
        else if (Output < outMin){
            Output = outMin;
        }

        lastPIDTime = pidTimeNow;
    }    
}