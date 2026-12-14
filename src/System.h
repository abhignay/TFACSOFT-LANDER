#include <PWMServo.h>

/*--------------------------------------------------------------------------------------------DEFINITIONS---------------------------------------------------------------------------------------------------------*/
// declaring servos
PWMServo ServoXPlus;
PWMServo ServoXMinus;
PWMServo ServoYPlus;
PWMServo ServoYMinus;

// declaring ESCs
PWMServo UpperESC;
PWMServo LowerESC;

// timings
uint32_t servoStartupMillis;

// servo misc
int angleNum;
int startupOne = 0;

// esc misc
int Upperpulse;
int Lowerpulse;
int thrttle = 0;

// others
float thrustMultiplier = 17.0306/16.04419;

/*------------------------------------------------------------------------------------------INITIALIZATION---------------------------------------------------------------------------------------------------------*/

// setting servo "center" positions
int centerXP = 91;
int centerXN = 81;
int centerYP = 89;
int centerYN = 85;

// angle cycle for each servo
int anglesXP[57] = {centerXP, centerXP, centerXP - 45, centerXP, centerXP + 45, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP - 45, centerXP, centerXP + 45, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP - 45, centerXP, centerXP + 45, centerXP, centerXP, centerXP + 15, centerXP + 15, centerXP + 15, centerXP + 30, centerXP + 30, centerXP + 30, centerXP + 45, centerXP + 45, centerXP + 45, centerXP, centerXP, centerXP - 15, centerXP - 15, centerXP - 15, centerXP - 30, centerXP - 30, centerXP - 30, centerXP - 45, centerXP - 45, centerXP - 45, centerXP};
int anglesXN[57] = {centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN + 45, centerXN, centerXN - 45, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN + 45, centerXN, centerXN - 45, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN - 45, centerXN, centerXN + 45, centerXN, centerXN, centerXN + 15, centerXN + 15, centerXN + 15, centerXN + 30, centerXN + 30, centerXN + 30, centerXN + 45, centerXN + 45, centerXN + 45, centerXN, centerXN, centerXN - 15, centerXN - 15, centerXN - 15, centerXN - 30, centerXN - 30, centerXN - 30, centerXN - 45, centerXN - 45, centerXN - 45, centerXN};
int anglesYP[57] = {centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP + 45, centerYP, centerYP - 45, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP + 45, centerYP, centerYP - 45, centerYP, centerYP, centerYP - 45, centerYP, centerYP + 45, centerYP, centerYP, centerYP + 15, centerYP + 15, centerYP + 15, centerYP + 30, centerYP + 30, centerYP + 30, centerYP + 45, centerYP + 45, centerYP + 45, centerYP, centerYP, centerYP - 15, centerYP - 15, centerYP - 15, centerYP - 30, centerYP - 30, centerYP - 30, centerYP - 45, centerYP - 45, centerYP - 45, centerYP};
int anglesYN[57] = {centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN - 45, centerYN, centerYN + 45, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN - 45, centerYN, centerYN + 45, centerYN, centerYN, centerYN - 45, centerYN, centerYN + 45, centerYN, centerYN, centerYN + 15, centerYN + 15, centerYN + 15, centerYN + 30, centerYN + 30, centerYN + 30, centerYN + 45, centerYN + 45, centerYN + 45, centerYN, centerYN, centerYN - 15, centerYN - 15, centerYN - 15, centerYN - 30, centerYN - 30, centerYN - 30, centerYN - 45, centerYN - 45, centerYN - 45, centerYN};

// mixer matrix
BLA::Matrix<3, 4> MAT_vaneMixer = {
    -1, 0, 1,
    0, -1, 1,
    1, 0, 1,
    0, 1, 1
};

/*------------------------------------------------------------------------------------------SERVO FUNCTIONS---------------------------------------------------------------------------------------------------------*/

void centerServo(){

    // centering servos
    ServoXPlus.write(centerXP);
    ServoXMinus.write(centerXN);
    ServoYPlus.write(centerYP);
    ServoYMinus.write(centerYN);

};


void servoStartup(){
    if (startupOne == 0 && initMS > 2500){
        if (angleNum <= 56){
            servoStatus = 1;
            if (millis() - servoStartupMillis >= 145){
                servoStartupMillis = millis();

                ServoXPlus.write(anglesXP[angleNum]);
                ServoXMinus.write(anglesXN[angleNum]);
                ServoYPlus.write(anglesYP[angleNum]);
                ServoYMinus.write(anglesYN[angleNum]);

                angleNum++;
                startupOne = 0;
            }
        }
        else{
            startupOne = 1;
            servoStatus = 0;
        }
    }

};

uint32_t servMillis;

// servo corrections
float corrections(float vaneAngle, float kPos, float kNeg){
    if (vaneAngle > 0.0f){
        return vaneAngle / kPos;
    }
    else {
        return vaneAngle / kNeg;
    }
}

// give PID angles as mma inputs and get individual servo angles
void writeServoAngles(){
    if (millis() - servMillis >= 20 && state != INIT){
        servMillis = millis();
        // motor mixing alg
        v1_command = corrections(-yawTilt - sX, 0.89f, 0.99f); // X+
        v2_command = corrections(pitchTilt - sY, 0.85f, 0.92f); // Y+
        v3_command = corrections(yawTilt - sX, 0.83f, 0.97f); // X-
        v4_command = corrections(-pitchTilt - sY, 1.00f, 1.00f); // Y-

        v1_command = constrain(v1_command, -45, 45);
        v2_command = constrain(v2_command, -45, 45);
        v3_command = constrain(v3_command, -45, 45);
        v4_command = constrain(v4_command, -45, 45);

        // write servo angles 
        ServoXPlus.write((int)(centerXP + v1_command + 0.5f));
        ServoXMinus.write((int)(centerXN + v3_command + 0.5f));

        ServoYPlus.write((int)(centerYP + v2_command + 0.5f));
        ServoYMinus.write((int)(centerYN + v4_command + 0.5f));
    }
}

void readServoAngle(){
    XPserv_Pos = ServoXPlus.read() - 91;
    XMserv_Pos = ServoXMinus.read() - 81;
    YPserv_Pos = ServoYPlus.read() - 89;
    YMserv_Pos = ServoYMinus.read() - 85;
}

/*------------------------------------------------------------------------------------------ESC FUNCTIONS---------------------------------------------------------------------------------------------------------*/


uint32_t throttleWriteTimer;
// esc throttle setting
void setESCThrottle(int UpperThrtl, int LowerrThrtl){
    if (millis() - throttleWriteTimer > 20){
        throttleWriteTimer = millis();
        if (state != INIT && UpperThrtl <= 85 && LowerrThrtl <= 85){ // as long as we are not in the initialize state we can change the throttle of the motors

            Upperpulse = map(UpperThrtl, 0, 100, 0, 180);
            Lowerpulse = map(LowerrThrtl, 0, 100, 0, 180);

            UpperESC.write(Upperpulse);
            LowerESC.write(Lowerpulse);

        }
    }

    // safety motor cutoff
    if (state == ABORT){ // cutoff motor thrust

        UpperESC.write(0);
        LowerESC.write(0);

        U_ESCthrtl = 0; // setting throttle to 0 as a backup
        L_ESCthrtl = 0;

    }
}


// function for writing throttle to esc from serial
void userWriteThrottle(){
    if (Serial.available()) {
        String input = Serial.readStringUntil('\n'); // Read user input
        input.trim(); // Remove newline and spaces
        thrttle = input.toInt(); // Convert to integer

        if (thrttle >= 0 && thrttle <= 100) {
        int puulse = map(thrttle, 0, 100, 0, 180); // Map to PWM range
        UpperESC.write(puulse); // 5% - 9g, 10% - 21g
        LowerESC.write(puulse); // 5% - 16g, 10% - 44g
        } else {
        Serial.println("Invalid input. Enter a number between 0 and 100.");
        }
    }
}

void readESCPulse(){
    U_ESCPulse = UpperESC.read();
    L_ESCPulse = LowerESC.read();
}

float throttleIDLE = 40.0f;
float takeOffRamp = 1000.0f;


void ESCStartup(float escFlightTime){
    if (escFlightTime <= 2.0){
        U_ESCthrtl = throttleIDLE; // startup throttle is 40%
        L_ESCthrtl = throttleIDLE * (1 + 0.08f); // startup throttle is 40%
    }
    else if (escFlightTime < 3.0){
        float ramp = escFlightTime - 2.0f; // ramp time is 1 secons
        float thr = throttleIDLE + (ramp * (64 - throttleIDLE)); 
        U_ESCthrtl = thr; // startup throttle is 40%
        L_ESCthrtl = thr * (1 + 0.08f); // startup throttle is 40%


    }
}

void ESCTakeOff(float escFlightTime){
    float r = constrain((millis() - takeOffStartMs)/800.0f, 0.0f, 1.0f); // ramp time is 0.8s
    float thro = 64 + (throttleOutput - 64) * r;
    U_ESCthrtl = thro;
    L_ESCthrtl = thro * (1 + 0.08f);

    if (L_ESCthrtl > 85.0f) {
        L_ESCthrtl = 85.0f;
        U_ESCthrtl = 85.0f / (1.0f + 0.08f);
    }

}

void ESCFlight(){
    float ThrottleTrim = 0.08;
    U_ESCthrtl = throttleOutput;
    L_ESCthrtl = (throttleOutput * (1 + ThrottleTrim));

    if (L_ESCthrtl > 85){
        L_ESCthrtl = 85;
        U_ESCthrtl = 85.0f / (1.0f + ThrottleTrim);
    }
}

void ESCLand(int alt){
    float t = (millis() - descentStartMs) / 1000.0f;
    float reireiramp = constrain(t / 0.3f, 0.0f, 1.0f);

    float landingthrott = descentThrottle + (63.0f - descentThrottle) * reireiramp;

    U_ESCthrtl = landingthrott;
    L_ESCthrtl = landingthrott * (1 + 0.08f);

    if (t > 2.5f || alt <= 10){
        U_ESCthrtl = 0;
        L_ESCthrtl = 0; // cutoff throttle when we want to land
    }
}

void ESCLanded(){
    U_ESCthrtl = 0;
    L_ESCthrtl = 0; // cutoff throttle when we want to land
}