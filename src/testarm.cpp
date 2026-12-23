//Code created by Zachary Wilczek on 12-13-2026
//EEEE685 Principles of Robotics Final Project
//Purpose: Test Arm code for the robot, using the Lynxmotion SSC-32 to control the MG90S servos on the EEZYbotARM
//Wiring: Mega Pin 16 (TX2) -> SSC-32 RX | Mega Pin 17 (RX2) -> SSC-32 TX | Mega GND -> SSC-32 GND
//In the serial output terminal, type "<channel> <pulse_us>" (ex. "17 1450) to move Shoulder to 1450 us

#include <Arduino.h>

const long SSC32_BAUD = 115200;

const uint8_t CH_BASE     = 16; //BASE servo pinout number
const uint8_t CH_SHOULDER = 17; //SHOULDER servo pinout number
const uint8_t CH_ELBOW    = 18; //ELBOW servo pinout number
const uint8_t CH_GRIPPER  = 19; //GRIPPER end effector servo pinout number

const uint16_t GRIPPER_CLOSED_US = 1850; //Closed gripper pulse width
const uint16_t BASE_LEFT_US      = 2000; //end position of the base servo
const uint16_t BASE_RIGHT_US     = 1000; //the other end position of the base servo
const uint16_t BASE_SWEEP_MS     = 1500; //Travel time per sweep leg (in ms)

bool baseTargetIsLeft = true;
unsigned long lastArmMoveTime = 0;
bool armSweeping = false;

//Tracking current pulse positions for safe, smooth stepping
uint16_t currentUs[4] = {1500, 1500, 1500, 1500};

void moveServoSafe(uint8_t channel, uint16_t pulseUs, uint16_t timeMs) {
    if (channel < 16 || channel > 19) { //the channel number entered in the terminal needs to be between 16 and 19, otherwise invalid
        Serial.println("Invalid channel! Use 16 (Base), 17 (Shoulder), 18 (Elbow), or 19 (Gripper).");
        return;
    }

    //Per-joint safety clamps so linkage cannot slam into hard stops
    uint16_t minLimit = 800;
    uint16_t maxLimit = 2200;
    if (channel == CH_SHOULDER || channel == CH_ELBOW) {
        minLimit = 800;
        maxLimit = 2200;
    } else if (channel == CH_GRIPPER) {
        minLimit = 1000;
        maxLimit = 1900;
    }

    uint16_t safeUs = constrain(pulseUs, minLimit, maxLimit);
    currentUs[channel - 16] = safeUs;

    Serial2.print('#');
    Serial2.print(channel);
    Serial2.print(" P");
    Serial2.print(safeUs);
    Serial2.print(" T");
    Serial2.print(timeMs);
    Serial2.print('\r');

    Serial.print("Moved CH ");
    Serial.print(channel);
    Serial.print(" -> ");
    Serial.print(safeUs);
    Serial.println(" us");
}

void moveAllHome(uint16_t timeMs) {
    for (uint8_t i = 0; i < 4; i++) {
        currentUs[i] = 1500;
    }
    Serial2.print("#16 P1500 #17 P1500 #18 P1500 #19 P1500 T");
    Serial2.print(timeMs);
    Serial2.print('\r');
    Serial.println("All joints -> 1500 us (HOME)");
}

void printStatus() {
    Serial.print("Current -> Base(16): "); Serial.print(currentUs[0]);
    Serial.print(" | Shoulder(17): ");     Serial.print(currentUs[1]);
    Serial.print(" | Elbow(18): ");        Serial.print(currentUs[2]);
    Serial.print(" | Gripper(19): ");      Serial.println(currentUs[3]);
}

void setup() {
    Serial.begin(115200);
    Serial2.begin(SSC32_BAUD);

    delay(500);
    //Initial reference pulse on boot
    Serial2.print("#16 P1500 #17 P1500 #18 P1500 #19 P1500\r");
    delay(1000);

    Serial.println("\n=== EEZYbotARM Interactive Calibration Ready ===");
    Serial.println("Commands:");
    Serial.println("  17 1400   -> Move channel 17 to 1400 us");
    Serial.println("  h         -> Return all joints to 1500 us Home");
    Serial.println("  s         -> Print current pulse positions");
    printStatus();
}

void loop() {
    if (Serial.available() > 0) {
        String input = Serial.readStringUntil('\n');
        input.trim();
        if (input.length() == 0) return;

        if (input.equalsIgnoreCase("h")) {
            moveAllHome(1200);
        } else if (input.equalsIgnoreCase("s")) {
            printStatus();
        } else {
            int spaceIdx = input.indexOf(' ');
            if (spaceIdx > 0) {
                uint8_t ch = input.substring(0, spaceIdx).toInt();
                uint16_t us = input.substring(spaceIdx + 1).toInt();
                moveServoSafe(ch, us, 600);
            } else {
                Serial.println("Format: '<channel> <pulse_us>' (e.g. '17 1450') or 'h'");
            }
        }
    }
}