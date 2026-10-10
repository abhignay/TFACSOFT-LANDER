#include <Servo.h>

// declaring servos
Servo ServoXPlus;
Servo ServoXMinus;
Servo ServoYPlus;
Servo ServoYMinus;

// declaring ESCs
Servo UpperESC;
Servo LowerESC;


// setting servo "center" positions
int centerXP = 95;
int centerXN = 83;
int centerYP = 100;
int centerYN = 90;

void centerServo(){

    // centering servos
    ServoXPlus.write(centerXP);
    ServoXMinus.write(centerXN);
    ServoYPlus.write(centerYP);
    ServoYMinus.write(centerYN);

};

uint32_t servoStartupMillis;
int angleNum;
int startupOne = 0;

// angle cycle for each servo
int anglesXP[35] = {centerXP, centerXP, centerXP - 50, centerXP, centerXP + 50, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP - 50, centerXP, centerXP + 50, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP - 50, centerXP, centerXP + 50, centerXP};
int anglesXN[35] = {centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN + 50, centerXN, centerXN - 50, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN + 50, centerXN, centerXN - 50, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN - 50, centerXN, centerXN + 50, centerXN};
int anglesYP[35] = {centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP + 50, centerYP, centerYP - 50, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP + 50, centerYP, centerYP - 50, centerYP, centerYP, centerYP - 50, centerYP, centerYP + 50, centerYP};
int anglesYN[35] = {centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN - 50, centerYN, centerYN + 50, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN - 50, centerYN, centerYN + 50, centerYN, centerYN, centerYN - 50, centerYN, centerYN + 50, centerYN};


void servoStartup(){
    if (startupOne == 0 && initMS > 3000){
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

void readServoAngle(){
    XPserv_Pos = ServoXPlus.read() - 95;
    XMserv_Pos = ServoXMinus.read() - 83;
    YPserv_Pos = ServoYPlus.read() - 100;
    YMserv_Pos = ServoYMinus.read() - 90;
}


// esc stuff
int pulse;

// esc throttle setting
void setESCThrottle(int throttle){
    if (state != INIT && throttle <= 5){ // as long as we are not in the initialize state we can change the throttle of the motors

        pulse = map(throttle, 0, 100, 1000, 2000);

        UpperESC.writeMicroseconds(pulse);
        LowerESC.writeMicroseconds(pulse);

    }

    // safety motor cutoff
    if (state == ABORT){ // cutoff motor thrust

        UpperESC.writeMicroseconds(1000);
        LowerESC.writeMicroseconds(1000);

        ESC_Throttle = 0; // setting throttle to 0 as a backup

    }
}

int thrttle = 0;
// function for writing throttle to esc from serial
void writeThrottle(){
    if (Serial.available()) {
        String input = Serial.readStringUntil('\n'); // Read user input
        input.trim(); // Remove newline and spaces
        thrttle = input.toInt(); // Convert to integer

        if (thrttle >= 0 && thrttle <= 100) {
        int puulse = map(thrttle, 0, 100, 1000, 2000); // Map to PWM range
        UpperESC.writeMicroseconds(puulse); // 5% - 9g, 10% - 21g
        LowerESC.writeMicroseconds(puulse); // 5% - 16g, 10% - 44g
        } else {
        Serial.println("Invalid input. Enter a number between 0 and 100.");
        }
    }
}