// declaring servo pins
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

void servoStartup(){

    // angle cycle for each servo
    int anglesXP[35] = {centerXP, centerXP, centerXP - 50, centerXP, centerXP + 50, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP - 50, centerXP, centerXP + 50, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP, centerXP - 50, centerXP, centerXP + 50, centerXP};
    int anglesXN[35] = {centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN + 50, centerXN, centerXN - 50, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN + 50, centerXN, centerXN - 50, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN, centerXN - 50, centerXN, centerXN + 50, centerXN};
    int anglesYP[35] = {centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP + 50, centerYP, centerYP - 50, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP, centerYP + 50, centerYP, centerYP - 50, centerYP, centerYP, centerYP - 50, centerYP, centerYP + 50, centerYP};
    int anglesYN[35] = {centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN - 50, centerYN, centerYN + 50, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN, centerYN - 50, centerYN, centerYN + 50, centerYN, centerYN, centerYN - 50, centerYN, centerYN + 50, centerYN};

    if (startupOne == 0 && initMS > 3000){
        if (angleNum <= 34){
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
        }
    }

};