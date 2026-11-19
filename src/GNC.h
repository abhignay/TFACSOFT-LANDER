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

void SetOutputLimits (double Min, double Max, float I_Term, float Output){
    if (Min > Max) return;
    outMin = Min;
    outMax = Max;

    if (Output > outMax) Output = outMax;
    else if (Output < outMin) Output = outMin;

    if (I_Term > outMax) I_Term = outMax;
    else if (I_Term <outMin) I_Term = outMin;
}

// general PID

void zeroIntegrator(){
    p_ITerm = 0;
    y_ITerm = 0;
    r_ITerm = 0;
}

void PID(){
    unsigned long pidTimeNow = millis();
    pidDelT = (pidTimeNow - lastPIDTime);

    SetOutputLimits(-45, 45, p_ITerm, pitchOutput);
    SetOutputLimits(-45, 45, y_ITerm, yawOutput);
    SetOutputLimits(-45, 45, r_ITerm, rollOutput);
    
    if (pidDelT >= SampleTime){
        // lastPIDTime = millis();
        
        /*-------------------------------------------------------------------Pitch Controller-------------------------------------------------------------------------------------------------------------------------------------------------------------------------------*/
        pitchErr = 0 - oriZ;
        p_setpoint = 2 * pitchErr;
        
        p_rateErr = p_setpoint - gz_deg;
        p_ITerm += (p_ki * p_rateErr * (pidDelT/1000.0f));

        if (p_ITerm > outMax){
            p_ITerm = outMax;
        }
        else if (p_ITerm < outMin){
            p_ITerm = outMin;
        }

        pitchOutput = (p_kp * p_rateErr) + p_ITerm;
        
        if (pitchOutput > outMax){
            pitchOutput = outMax;
        }
        else if (pitchOutput < outMin){
            pitchOutput = outMin;
        }

        /*---------------------------------------------------------------------Yaw Controller-------------------------------------------------------------------------------------------------------------------------------------------------------------------------------*/
        yawErr = 0 - oriY;
        y_setpoint = 2 * yawErr;
        
        y_rateErr = y_setpoint - gy_deg;
        y_ITerm += (y_ki * y_rateErr * (pidDelT/1000.0f));

        if (y_ITerm > outMax){
            y_ITerm = outMax;
        }
        else if (y_ITerm < outMin){
            y_ITerm = outMin;
        }

        yawOutput = (y_kp * y_rateErr) + y_ITerm;
        
        if (yawOutput > outMax){
            yawOutput = outMax;
        }
        else if (yawOutput < outMin){
            yawOutput = outMin;
        }

        /*---------------------------------------------------------------------Roll Controller-------------------------------------------------------------------------------------------------------------------------------------------------------------------------------*/
        rollErr = 0 - oriX;
        r_setpoint = 2 * rollErr;
        
        r_rateErr = r_setpoint - gx_deg;
        r_ITerm += (r_ki * r_rateErr * (pidDelT/1000.0f));

        if (r_ITerm > outMax){
            r_ITerm = outMax;
        }
        else if (r_ITerm < outMin){
            r_ITerm = outMin;
        }

        // rollOutput = (r_kp * r_rateErr) + r_ITerm;
        rollOutput = 0;
        
        if (rollOutput > outMax){
            rollOutput = outMax;
        }
        else if (rollOutput < outMin){
            rollOutput = outMin;
        }

        lastPIDTime = pidTimeNow;
    }    
}