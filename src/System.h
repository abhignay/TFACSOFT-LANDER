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
int centerXP = 95;
int centerXN = 81;
int centerYP = 89;
int centerYN = 86;

// angle cycle for each servo
int anglesXP[35] = {centerXP, centerXP, centerXP - 45, centerXP, centerXP + 45, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP - 45, centerXP, centerXP + 45, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP - 45, centerXP, centerXP + 45, centerXP};
int anglesXN[35] = {centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN + 45, centerXN, centerXN - 45, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN + 45, centerXN, centerXN - 45, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN - 45, centerXN, centerXN + 45, centerXN};
int anglesYP[35] = {centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP + 45, centerYP, centerYP - 45, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP + 45, centerYP, centerYP - 45, centerYP, centerYP, centerYP - 45, centerYP, centerYP + 45, centerYP};
int anglesYN[35] = {centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN - 45, centerYN, centerYN + 45, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN - 45, centerYN, centerYN + 45, centerYN, centerYN, centerYN - 45, centerYN, centerYN + 45, centerYN};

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
    if (startupOne == 0 && initMS > 5000){
        if (angleNum <= 34){
            servoStatus = 1;
            if (millis() - servoStartupMillis >= 150){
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

// give PID angles as mma inputs and get individual servo angles
void writeServoAngles(){
    if (millis() - servMillis >= 20 && state != INIT){
        servMillis = millis();
        // motor mixing alg
        v1_command = -yawTilt - rollSpin;
        v2_command = pitchTilt - rollSpin;
        v3_command = yawTilt - rollSpin;
        v4_command = -pitchTilt - rollSpin;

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
    XPserv_Pos = ServoXPlus.read() - 95;
    XMserv_Pos = ServoXMinus.read() - 81;
    YPserv_Pos = ServoYPlus.read() - 89;
    YMserv_Pos = ServoYMinus.read() - 86;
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

void ESCStartup(){
    U_ESCthrtl = 40; // startup throttle is 40%
    L_ESCthrtl = 40; // startup throttle is 40%
}

void ESCFlight(){
    float ThrottleTrim = 0;
    U_ESCthrtl = (throttleOutput * (1 + ThrottleTrim));
    L_ESCthrtl = (throttleOutput * (1 - ThrottleTrim));
}

void ESCLand(){
    U_ESCthrtl = 0;
    L_ESCthrtl = 0; // cutoff throttle when we want to land
}