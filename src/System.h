// declaring servos
PWMServo ServoXPlus;
PWMServo ServoXMinus;
PWMServo ServoYPlus;
PWMServo ServoYMinus;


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
            if (millis() - servoStartupMillis >= 300){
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

    // Serial.print("Servo - ");
    // Serial.print(XMserv_Pos);
    // Serial.println();
}