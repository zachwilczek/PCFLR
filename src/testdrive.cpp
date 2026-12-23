//Code created by Zachary Wilczek on 12-05-2026
//Last Updated: 12-14-2026
//EEEE685 Principles of Robotics Final Project
//Purpose: Test drive code for the robot, using the Arduino Motor Shield REV3 to control the motors and encoders for PID feedback loop.
// The Lynxmotion SSC-32 board was used for controlling the servos on the EEZYbotARM

#include <Arduino.h>
#include <QTRSensors.h>

//Arduino Motor Shield REV3 Pin Definitions
//PWM = Set PWM value (0-255) to control speed analogWrite(PWM_L, 255);
//DIR = Set HIGH or LOW to spin forward or reverse digitalWrite(DIR_L, HIGH); HIGH = Forward on Left, LOW = Forward on Right
//BRAKE = Set HIGH to brake, LOW to disengage brake digitalWrite(BRAKE_L, LOW);
//LEFT MOTOR CONFIGURATION
const uint8_t PWM_L = 11,  DIR_L = 13, BRAKE_L = 8, FWD_DIR_L = HIGH;;
//RIGHT MOTOR CONFIGURATION
const uint8_t PWM_R = 3, DIR_R = 12, BRAKE_R = 9, FWD_DIR_R = LOW;

//baud rate to communicate with the SSC32 board
const long SSC32_BAUD = 115200;
const uint8_t CH_BASE    = 16; //BASE servo pinout number
const uint8_t CH_GRIPPER = 19; //GRIPPER End Effector servo pinout number

const uint16_t GRIPPER_CLOSED_US = 1900; //Closed gripper pulse width (adjust if needed for your claw)
const uint16_t BASE_LEFT_US      = 1850; //end position of the base servo
const uint16_t BASE_RIGHT_US     = 1300; //the other end position of the base servo
const uint16_t BASE_SWEEP_MS     = 800; //Travel time per sweep leg (in ms)

bool baseTargetIsLeft = true;
unsigned long lastArmMoveTime = 0;
bool armSweeping = false;

//Arduino Mega 2560 Encoder Interrupt Pins
//triggers an ISR (Interrupt Service Routine) immediately on a signal change, used for PID control
const uint8_t ENC_L_A = 20, ENC_L_B = 21;
const uint8_t ENC_R_A = 18, ENC_R_B = 19;

//QTR-MD-08RC Reflectance Sensor CONFIGURATION
QTRSensors qtr;
const uint8_t SensorCount = 8;
uint16_t sensorValues[SensorCount]; //sets up the 8 channel array to hold the sensor values
const uint8_t SensorPins[SensorCount] = {22, 23, 24, 25, 26, 27, 28, 29}; //pins for the QTR sensors
const uint8_t EmitterPin = 30; //pin for the QTR emitter

const uint16_t LINE_THRESHOLD = 400; //Minimum calibrated sensor value (0..1000) to count as seeing the black line

//Encoder and Timing Constants
const float COUNTS_PER_REV = 1795.92f; //Pololu QTR Reflectance Sensor Item #4846: 74.83:1 gearbox * 24 edges (CHANGE on Channel A only), f for float identification
const unsigned long SAMPLE_TIME_MS = 20; //20ms = 50Hz PID loop

//Wheel speed trim multipliers
const float LEFT_RPM_SCALE  = 1.00f;
const float RIGHT_RPM_SCALE = 1.00f; //Acting as an offset multiplier, reduced RPM slightly to balance right motor speed

volatile long ticksL = 0; //volatile tick counters updated inside ISRs for Left Motor
volatile long ticksR = 0; //volatile tick counters updated inside ISRs for Right Motor

void isrLeft() {
    if (digitalRead(ENC_L_B) == digitalRead(ENC_L_A)) { //Reading B input to determine direction on Channel A edge
        ticksL++;
    } else {
        ticksL--;
    }
}

void isrRight() {
    if (digitalRead(ENC_R_B) == digitalRead(ENC_R_A)) { //Reading B input to determine direction on Channel A edge
        ticksR--; //Inverted relative to Left so positive = forward on both sides
    } else {
        ticksR++;
    }
}

class PIDLoop {
    public:
        float Kp, Ki, Kd; //PID constants, Kp = proportional, Ki = integral, Kd = derivative
        float minPWM; // Per-motor static friction feedforward floor, helps fix the difference of friction between the gear motors
        float integral = 0.0f; //integral term
        float prevError = 0.0f; //previous error term

        PIDLoop (float p, float i, float d, float ffPWM) : Kp(p), Ki(i), Kd(d), minPWM(ffPWM) {} //constructor to initialize PID constants

        void reset() {
            integral = 0.0f;
            prevError = 0.0f;
        }

        int compute(float setpointRPM, float measuredRPM, float dtSec) {
            if (setpointRPM <= 0.5f){
                integral = 0.0f;
                prevError = 0.0f;
                return 0;
            }
            float error = setpointRPM - measuredRPM; //calculates the error between the desired RPM and the measured RPM
            integral = constrain(integral + error * dtSec, -15.0f, 25.0f); //integral term is constrained to prevent windup
            float derivative = (error - prevError) / dtSec; //derivative term is calculated based on the change in error over time (dtSec)
            prevError = error; //update previous error for next iteration

            //100 PWM feedforward overcomes static friction immediately without waiting for integral windup
            float output = minPWM + (Kp * error) + (Ki * integral) + (Kd * derivative);
            return (int)round(constrain(output, 0.0f, 255.0f)); //return the PID output constrained to the range of 0 to 255 (set to 0 to prevent tires from going backwards)
        }
};

PIDLoop pidLeft(2.2f, 2.5f, 0.03f, 25.0f);
PIDLoop pidRight(2.2f, 2.5f, 0.03f, 25.0f);

//Line-Following PID Gains for Steering
float gain_Kp = 0.0005f; //Proportional gain for line-following PID controller, converts position error into a speed adjustment for the motors
float gain_Kd = 0.00009f; //Integral gain for line-following PID controller, dampens oscillations, puts control loop into a "box"
float baseRPM = 4.0f; //Base speed for the robot in RPM, used as a reference for the PID controller
int lastlineError = 0; //last line error, used for derivative term in line-following PID controller
bool wasOnLine = false; //flag to indicate if the robot is currently on the line, used for line-following logic

unsigned long lastTime = 0; //last time the PID loop was run, used to calculate dtSec
long prevTicksL = 0; //previous tick count for Left Motor, used to calculate measuredRPM
long prevTicksR = 0; //previous tick count for Right Motor, used to calculate measuredRPM

void moveServoSSC32(uint8_t channel, uint16_t pulseUs, uint16_t timeMs) {
    pulseUs = constrain(pulseUs, 800, 2200);
    Serial2.print('#');
    Serial2.print(channel);
    Serial2.print(" P");
    Serial2.print(pulseUs);
    Serial2.print(" T");
    Serial2.print(timeMs);
    Serial2.print('\r');
}

//Non-blocking arm update: keeps gripper closed and sweeps base 1850 <-> 1300 while line is detected
void updateArm(bool lineIsDetected, unsigned long nowMs) {
    if (lineIsDetected) {
        if (!armSweeping || (nowMs - lastArmMoveTime >= (BASE_SWEEP_MS + 100))) {
            uint16_t targetBaseUs = baseTargetIsLeft ? BASE_LEFT_US : BASE_RIGHT_US;

            // Send base sweep target + closed gripper command in one SSC-32 packet (Shoulder & Elbow untouched)
            Serial2.print('#'); Serial2.print(CH_BASE);    Serial2.print(" P"); Serial2.print(targetBaseUs);
            Serial2.print(" #"); Serial2.print(CH_GRIPPER); Serial2.print(" P"); Serial2.print(GRIPPER_CLOSED_US);
            Serial2.print(" T"); Serial2.print(BASE_SWEEP_MS);
            Serial2.print('\r');

            baseTargetIsLeft = !baseTargetIsLeft;
            lastArmMoveTime = nowMs;
            armSweeping = true;
        }
    } else {
        //Line lost: reset trigger so sweep resumes immediately once line is reacquired
        armSweeping = false;
    }
}

bool lineDetected(const uint16_t* values, uint8_t count, uint16_t threshold) {
    for (uint8_t i = 0; i < count; i++) {
        if (values[i] > threshold) {
            return true; //if any sensor value is above the threshold, return true
        }
    }
    return false; //if no sensor values are above the threshold, return false
}

//The function to drive the motors, takes in the PWM pin, DIR pin, and the desired PWM value (speed) as parameters, (Accounts for Inverted Right Motor Polarity)
void driveMotor(uint8_t pwmPin, uint8_t dirPin, uint8_t forwardDir, int pwmVal) {
    if (pwmVal >= 0) {
        digitalWrite(dirPin, forwardDir); //Forward 
        analogWrite(pwmPin, pwmVal);
    } else {
        digitalWrite(dirPin, !forwardDir); //Reverse
        analogWrite(pwmPin, -pwmVal);
    }
}

void setup() {
    Serial.begin(115200); //initializes serial communication in the terminal for debugging
    Serial2.begin(SSC32_BAUD);
    //initializing the Motor Shield REV3 pins as outputs
    pinMode(DIR_L, OUTPUT); pinMode(PWM_L, OUTPUT); pinMode(BRAKE_L, OUTPUT);
    pinMode(DIR_R, OUTPUT); pinMode(PWM_R, OUTPUT); pinMode(BRAKE_R, OUTPUT);
    digitalWrite(BRAKE_L, LOW); //release brake on Left Motor
    digitalWrite(BRAKE_R, LOW); //release brake on Right Motor

    //initializing the Encoder pins as inputs and attaching hardware interrupts
    pinMode(ENC_L_A, INPUT_PULLUP); pinMode(ENC_L_B, INPUT_PULLUP);
    pinMode(ENC_R_A, INPUT_PULLUP); pinMode(ENC_R_B, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(ENC_L_A), isrLeft, CHANGE); //attach interrupt to Left Motor Encoder Channel A
    attachInterrupt(digitalPinToInterrupt(ENC_R_A), isrRight, CHANGE); //attach interrupt to Right Motor Encoder Channel A

    //initialize the Base servo reference and close Gripper immediately
    delay(300);
    Serial2.print("#16 P1500 #19 P");
    Serial2.print(GRIPPER_CLOSED_US);
    Serial2.print('\r');

    //configuring the QTR-MD-08RC Reflectance Sensor
    qtr.setTypeRC();
    qtr.setSensorPins(SensorPins, SensorCount);
    qtr.setEmitterPin(EmitterPin);

    //calibrating the QTR-MD-08RC Reflectance Sensor (need to move PCLFR's sensor over a bar code or the black line to calibrate)
    pinMode(LED_BUILTIN, OUTPUT); //initializes the built-in LED pin as an output for feedback during calibration
    digitalWrite(LED_BUILTIN, HIGH);
    for (int i = 0; i < 200; i++) {
        qtr.calibrate();
        delay(20);
    }
    digitalWrite(LED_BUILTIN, HIGH); //turns on the built-in LED to indicate calibration is complete

    lastTime = millis(); //initializes lastTime for the PID loop timing
}

void loop() {
    unsigned long currentTime = millis(); //grabs the current time in milliseconds
    if (currentTime - lastTime >= SAMPLE_TIME_MS) { //checks if the sample time has elapsed (20ms for 50Hz PID loop)
        float dtSec = (currentTime - lastTime) / 1000.0f; //calculates the time difference in seconds
        lastTime = currentTime; //updates lastTime for the next loop
        
        //Step 1: Read the Black Line for QTR Reflectance Sensor
        uint16_t position = qtr.readLineBlack(sensorValues); //reads the position of the black line and stores it in the position variable
        //also fills the sensorValues array with the raw sensor readings

        bool onLine = lineDetected(sensorValues, SensorCount, LINE_THRESHOLD);

        //Update EEZYbotARM (Gripper stays closed; Base sweeps 1850 <-> 1300 while onLine is true)
        updateArm(onLine, currentTime);

        float targetRPM_L = 0.0f;
        float targetRPM_R = 0.0f;
        
        if (onLine) {
            //Reset the derivative history on first frame entering the line to prevent a spike
            if (!wasOnLine) {
                lastlineError = (int)position - 3500;
                pidLeft.reset();
                pidRight.reset();
                wasOnLine = true;
            }

            int lineError = (int)position - 3500;
            float lineDerivative = (lineError - lastlineError) / dtSec;
            lastlineError = lineError;

            // Steering adjustment in RPM
            float turnRPM = (gain_Kp * lineError) + (gain_Kd * lineDerivative);

            targetRPM_L = constrain((baseRPM - turnRPM) * LEFT_RPM_SCALE, 0.0f, 10.0f); //calculates the left motor RPM based on the base RPM and turn RPM to turn the robot towards the line
            targetRPM_R = constrain((baseRPM + turnRPM) * RIGHT_RPM_SCALE, 0.0f, 10.0f); //calculates the right motor RPM based on the base RPM and turn RPM to turn the robot towards the line
        } else {
            //When no black line is detected: drive both motors straight forward until the line is detected again
            wasOnLine = false;
            lastlineError = 0;
            targetRPM_L = baseRPM * LEFT_RPM_SCALE;
            targetRPM_R = baseRPM * RIGHT_RPM_SCALE;
        }

        //Step 2: Measure Wheel RPMs from Encoders
        noInterrupts(); //disable interrupts to read the tick counts atomically
        long currentTicksL = ticksL; //reads the current tick count for the Left Motor
        long currentTicksR = ticksR; //reads the current tick count for the Right Motor
        interrupts(); //re-enable interrupts

        float rpmL = ((currentTicksL - prevTicksL)/COUNTS_PER_REV)/dtSec * 60.0f; //calculates the Left Motor RPM based on the tick count difference and time difference
        float rpmR = ((currentTicksR - prevTicksR)/COUNTS_PER_REV)/dtSec * 60.0f; //calculates the Right Motor RPM based on the tick count difference and time difference
        prevTicksL = currentTicksL; //updates the previous tick count for the Left Motor
        prevTicksR = currentTicksR; //updates the previous tick count for the Right Motor

        //Step 3: Compute Motor PWM and Drive for the Motors
        int pwmL = pidLeft.compute(targetRPM_L, rpmL, dtSec); //computes the PWM value for the Left Motor based on the target RPM and measured RPM
        int pwmR = pidRight.compute(targetRPM_R, rpmR, dtSec); //computes the PWM value for the Right Motor based on the target RPM and measured RPM

        driveMotor(PWM_L, DIR_L, FWD_DIR_L, pwmL); //drives the Left Motor with the computed PWM value
        driveMotor(PWM_R, DIR_R, FWD_DIR_R, pwmR); //drives the Right Motor with the computed PWM value (inverted polarity)

        //Serial Debugging Output
        static unsigned long prevPrintTime = 0; //variable to store the last time the debug output was printed
        if (millis() - prevPrintTime >= 500) { //Serial Output every 500ms for debugging purposes
            prevPrintTime = millis();
            Serial.print("Mode:"); Serial.print(onLine ? "PID" : "SEEK");
            Serial.println(); //new line on Serial Output
            Serial.print(" | Position: "); Serial.print(position);
            Serial.println();
            Serial.print(" | Left RPM: "); Serial.print(rpmL); 
            Serial.println();
            Serial.print(" | Right RPM: "); Serial.print(rpmR);
            Serial.println();
            Serial.print(" | Left PWM: "); Serial.print(pwmL);
            Serial.println();
            Serial.print(" | Right PWM: "); Serial.print(pwmR);
            Serial.println();
        }
    }
}