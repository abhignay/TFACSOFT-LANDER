#include <Orientation.h>

/*--------------------------------------------------------------------------------------------DEFINITIONS---------------------------------------------------------------------------------------------------------*/
// ori timings
uint64_t thisLoopMicros = 0; // Stores microsecond timestamp for current loop
uint64_t lastOriUpdate = 0; // Stores microsecond timestamp for last time orientation updated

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

void AltitudeOutputLimits (double Min, double Max, float I_Term, float Output){
    if (Min > Max) return;
    altOutMin = Min;
    altOutMax = Max;

    if (Output > altOutMax) Output = altOutMax;
    else if (Output < altOutMin) Output = altOutMin;

    // if (I_Term > altOutMax) I_Term = altOutMax;
    // else if (I_Term <altOutMin) I_Term = altOutMin;
}

// general PID

void zeroIntegrator(){
    p_ITerm = 0;
    y_ITerm = 0;
    r_ITerm = 0;
}

bool firstITerm;
void attitudePID(bool rollOnly = false){
    unsigned long pidTimeNow = millis();
    pidDelT = (pidTimeNow - lastPIDTime);

    SetOutputLimits(-45, 45, p_ITerm, pitchOutput);
    SetOutputLimits(-45, 45, y_ITerm, yawOutput);
    SetOutputLimits(-45, 45, r_ITerm, rollOutput);

    if (pidDelT > 20.0f) {     
        lastPIDTime = pidTimeNow;
        return;              
    }
    
    if (pidDelT >= SampleTime){
        // lastPIDTime = millis();

        // correcting for heading by converting errors from world frame to body frame
        float psiHeading = oriX * DEG_TO_RAD;
        pitchErr = oriZ_sp - oriZ;
        yawErr = oriY_sp - oriY;

        pitchErr_B = cos(psiHeading) * pitchErr - sin(psiHeading) * yawErr;
        yawErr_B = sin(psiHeading) * pitchErr + cos(psiHeading) * yawErr;

        if (firstITerm){
            p_ITerm = y_ITerm = r_ITerm = 0;
            firstITerm = false;
            return;
        }

        // make sure integration doesn't happen when something is messed up
        bool smallTilt = (fabs(oriY) < 15.0f && fabs(oriZ) < 15.0f);
        if (!rollOnly){
            /*-------------------------------------------------------------------Pitch Controller-------------------------------------------------------------------------------------------------------------------------------------------------------------------------------*/
            p_setpoint = 3.5 * pitchErr_B;
            
            p_rateErr = p_setpoint - gz_deg;

            if (smallTilt){
                p_ITerm += (p_ki * p_rateErr * (pidDelT/1000.0f));
            }

            p_ITerm = constrain(p_ITerm, -15, 15);

            if (p_ITerm > outMax){
                p_ITerm = outMax;
            }
            else if (p_ITerm < outMin){
                p_ITerm = outMin;
            }

            pitchOutput = (p_kp * p_rateErr) + p_ITerm - 24.0f;
            
            if (pitchOutput > outMax){
                pitchOutput = outMax;
            }
            else if (pitchOutput < outMin){
                pitchOutput = outMin;
            }

            /*---------------------------------------------------------------------Yaw Controller-------------------------------------------------------------------------------------------------------------------------------------------------------------------------------*/
            y_setpoint = 3.5 * yawErr_B;
            
            y_rateErr = y_setpoint - gy_deg;

            if (smallTilt){
                y_ITerm += (y_ki * y_rateErr * (pidDelT/1000.0f));
            }

            y_ITerm = constrain(y_ITerm, -10, 10);

            if (y_ITerm > outMax){
                y_ITerm = outMax;
            }
            else if (y_ITerm < outMin){
                y_ITerm = outMin;
            }

            yawOutput = (y_kp * y_rateErr) + y_ITerm + 1.5f;
            
            if (yawOutput > outMax){
                yawOutput = outMax;
            }
            else if (yawOutput < outMin){
                yawOutput = outMin;
            }
        }
        else{
            pitchOutput = 0;
            yawOutput = 0;
            p_ITerm = 0;
            y_ITerm = 0;
        }
        /*---------------------------------------------------------------------Pre Roll Clamping-------------------------------------------------------------------------------------------------------------------------------------------------------------------------------*/
        yawTilt = constrain (yawOutput, -35.0f, 35.0f);
        pitchTilt = constrain (pitchOutput, -35.0f, 35.0f);

        float yawRoom = 35 - fabs(yawTilt);
        float pitchRoom = 35 - fabs(pitchTilt);
        float maxRoom = yawRoom + pitchRoom;

        /*---------------------------------------------------------------------Roll Controller-------------------------------------------------------------------------------------------------------------------------------------------------------------------------------*/
        float ROLL_TRIM;


        if (state == MOTOR_STARTUP){
            ROLL_TRIM = 3.0f;
        }
        else{
            ROLL_TRIM = 5.0f;
        }

        rollErr = 0.0f - oriX;

        // wrap around roll error
        if (rollErr > 180) rollErr -= 360;
        if (rollErr < -180) rollErr += 360;

        r_setpoint = 0.5 * rollErr; // actual gain is 1.4
        r_setpoint = constrain(r_setpoint, -20.0f, 20.0f);
        
        r_rateErr = r_setpoint - gx_deg;

        float rollTry = (r_kp * r_rateErr) + r_ITerm + ROLL_TRIM;

        if (fabs(2.0f * rollTry) <= maxRoom){
            r_ITerm += (r_ki * r_rateErr * (pidDelT/1000.0f));
            r_ITerm = constrain(r_ITerm, -10, 10);
        }
        
        rollOutput = (r_kp * r_rateErr) + r_ITerm + ROLL_TRIM;
        rollOutput = constrain(rollOutput, -45.0f, 45.0f);
        /*---------------------------------------------------------------------Vane Clamping-------------------------------------------------------------------------------------------------------------------------------------------------------------------------------*/

        float totalRoom = 2.0f * rollOutput;
        spinClamped = fabs(totalRoom) > maxRoom;
        totalRoom = constrain(totalRoom, -maxRoom, maxRoom);

        float half = 0.5f * totalRoom;
        sX = half, sY = half;

        if (fabs(half) > pitchRoom){
            sY = copysign(pitchRoom, half);
            sX = totalRoom - sY;
        }
        else if (fabs(half) > yawRoom){
            sX = copysign(yawRoom, half);
            sY = totalRoom - sX;
        }

        lastPIDTime = pidTimeNow;
    }    
}

float thrust_To_throttle(float thrust){
    return (0.0104 * pow(thrust, 3)) + (-0.364 * pow(thrust, 2)) + (7.2 * thrust) + 0.329;

}

bool firstALTTERM;

void altitudePID(){
    unsigned long altpidNow = millis();
    altDelT = (altpidNow - lastAltTime);

    if (altDelT > 20.0f) {     
        lastAltTime = altpidNow;
        return;              
    }

    AltitudeOutputLimits(15, 20.5, alt_ITerm, hoverAltOutput);
    
    if (altDelT >= altSampleTime){

        if (firstALTTERM){
            alt_ITerm = 0;
            firstALTTERM = false;
            return;
        }
        
        /*-------------------------------------------------------------------Hover Controller-------------------------------------------------------------------------------------------------------------------------------------------------------------------------------*/
        altErr = 0.9 - lidarAltm;
        alt_setpoint = alt_Kp_outer * altErr;
        alt_setpoint = constrain(alt_setpoint, -0.5f, 0.5f);
        
        alt_rateErr = alt_setpoint - lidarVel;
        alt_ITerm += (alt_ki * alt_rateErr * (altDelT/1000.0f));
        alt_ITerm = constrain(alt_ITerm, -2.0f, 2.0f);

        // if (alt_ITerm > altOutMax){
        //     alt_ITerm = altOutMax;
        // }
        // else if (alt_ITerm < altOutMin){
        //     alt_ITerm = altOutMin;
        // }
    
        /*-------------------------------------------------------------------Hover Feedforward-------------------------------------------------------------------------------------------------------------------------------------------------------------------------------*/
        float c = (cos(oriY * DEG_TO_RAD) * cos(oriZ * DEG_TO_RAD));

        if (c < 0.7f){
            c = 0.7f; // clamp c
        }

        float hoverFF = 17.4 / c;

        hoverAltOutput = (alt_kp * alt_rateErr) + alt_ITerm + hoverFF;
        
        if (hoverAltOutput > altOutMax){
            hoverAltOutput = altOutMax;
        }
        else if (hoverAltOutput < altOutMin){
            hoverAltOutput = altOutMin;
        }

        throttleOutput = thrust_To_throttle(hoverAltOutput);
        throttleOutput = constrain(throttleOutput, 60, 85);

        lastAltTime = altpidNow;
    }   
}

void positionPID(){
    unsigned long posPIDnow = millis();
    posDelT = posPIDnow - lastPostime;

    bool hovering = (state == HOVER || state == END_OF_HOVER);
    if (!hovering && state != DESCENT){
        firstPosTerm = true;
        posGood = false;
        posX_ITerm = posY_ITerm = 0;
        posX_Output = posY_Output = 0;
        oriY_sp = oriZ_sp = 0;
        return;
    }

    if (posDelT > 20){
        lastPostime = posPIDnow;
        return;
    }

    if (posDelT >= posPIDsampleTime){
        float dt = posDelT / 1000.0f;
        lastPostime = posPIDnow;

        if (firstPosTerm){
            posX = posY = 0;
            posX_ITerm = posY_ITerm = 0;
            firstPosTerm = false;
            return;
        }

        posGood = flowOK && (micros() - flowLastFramesUs < 100000) && fabs(flowVx) < 1.0f && fabs(flowVy) < 1.0f;

        if (hovering && posGood){
            // setting to world frame
            float c = cos(oriX * DEG_TO_RAD);
            float s = sin(oriX * DEG_TO_RAD);
            velWX = c * flowVx - s * flowVy;
            velWY = s * flowVx + c * flowVy;

            posX += velWX * dt;
            posY += velWY * dt;

            // outer rate loop
            posX_setpoint = constrain(pos_Kp_outer * (0 - posX), -0.3f, 0.3f);
            posY_setpoint = constrain(pos_Kp_outer * (0 - posY), -0.3f, 0.3f);

            // inner position loop
            posX_rateErr = posX_setpoint - velWX;
            posY_rateErr = posY_setpoint - velWY;

            posX_ITerm = constrain(posX_ITerm + pos_ki * posX_rateErr * dt, -4.0f, 4.0f);
            posY_ITerm = constrain(posY_ITerm + pos_ki * posY_rateErr * dt, -4.0f, 4.0f);

            posX_Output = constrain(pos_kp * posX_rateErr + posX_ITerm, -posOutMax, posOutMax);
            posY_Output = constrain(pos_kp * posY_rateErr + posY_ITerm, -posOutMax, posOutMax);
        }
        else{
            posX_Output = posX_ITerm;
            posY_Output = posY_ITerm;
        }

        oriZ_sp = POS_CTRL_ON ? posX_Output : 0;
        oriY_sp = POS_CTRL_ON ? posY_Output : 0;
    }
}

void controllers(bool rollOnly = false){
    positionPID();
    attitudePID(rollOnly);
    altitudePID();
}

bool rollResetOnce = false;
void resetRollIntegrator(){
    if (!rollResetOnce){
        r_ITerm = 0;
        rollResetOnce = true;
    }
}