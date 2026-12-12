#include "TeensyStepDriver.h"

// Pin definitions
const int X_STEP_PIN = 2;
const int X_DIR_PIN  = 3;
const int Y_STEP_PIN = 4;
const int Y_DIR_PIN  = 5;
const int SPARK_GAP_PIN = A0; // Connected to opto-isolated voltage sensor
const long SHORT_CIRCUIT_THRESHOLD = 0.2;
const long OPEN_CIRCUIT_THRESHOLD = 0.8;

const int EnablePin = 6;
const int EStopPin = 7;

const int faultPins[] = {8, 9, 10};

long currentX = 0;
long currentY = 0;
long targetX = 0;
long targetY = 0;

// declarations for stepper motor motion
const float MaxSpeed = 400.0f; // steps / second
const float Acceleration = 800.0f; // steps / second^2

// stepper motor specs
const uint16_t StepsPerRev = 200;
const uint16_t MicroStepsPerStep = 16;
const float MovementPerRev = 8.0f; // in milimeters ( must be float for proper calc below)

// calculates steps per milimeter from above specs
const float XStepsPerMM = (StepsPerRev * MicroStepsPerStep) / MovementPerRev;
const float YStepsPerMM = XStepsPerMM;

// working boundaries in mm
const float XMax = 304.8f;
const float YMax = 304.8f;

const float XMin = 0.0f;
const float YMin = 0.0f;

/***************************************************/
/*  FNC 003                                        */
/***************************************************/
const float homeX = 330.0f;
const float homeY = 330.0f;

StepMotor motorX(X_STEP_PIN, X_DIR_PIN, TMR1, TMR1, true);
StepMotor motorY(Y_STEP_PIN, Y_DIR_PIN, TMR2, TMR2);

// Position History Circular Buffer (For backtracking)
const int HISTORY_SIZE = 128;
int historyX[HISTORY_SIZE];
int historyY[HISTORY_SIZE];
int historyHead = 0;

bool positionReferenced = false; 

// state machine to prevent multiple operating modes from being simultaneously true
enum class MachineState {
    Idle,
    Running,
    Stopped,
    Stopping,
    Homing,
    Fault
};
MachineState currentState = MachineState::Idle; // default state is idle

// enumerates Faults so that we can differentiate.
enum class FaultCode {
    None,
    EmergencyStop,
    WorkspaceViolation,
    SensorFailure,
    MotorFailure,
    SparkGapFailure,
    WireTensionFailure,
    WireVoltageError,
    InvalidGCode
};
FaultCode currentFault = FaultCode::None; // default fault is no fault

const int digitalPins[] = {X_STEP_PIN, X_DIR_PIN, Y_STEP_PIN, Y_DIR_PIN, 
                    EnablePin, EStopPin, 
                    faultPins[0], faultPins[1], faultPins[2]};
const int analogPins[] = {SPARK_GAP_PIN};

const int numDigitalPins = sizeof(digitalPins) / sizeof(digitalPins[0]);
const int numAnalogPins = sizeof(analogPins) / sizeof(analogPins[0]);

void setup() {
    // assuming active HIGH enable inputs for motors
    digitalWrite(EnablePin, LOW); // low disables drivers, ie active high signal
    pinMode(EnablePin, OUTPUT); // sets EnablePin as an output

    pinMode(EStopPin, INPUT_PULLUP); // input reads low under normal operations and high when engaged

    // Initialize fault output pins
    for (int i = 0; i < 3; i++) {
        pinMode(faultPins[i], OUTPUT);
        digitalWrite(faultPins[i], LOW);
    }

    for (int i = 0; i < 3; i++) {
        pinMode(faultPins[i], OUTPUT);
        digitalWrite(faultPins[i], LOW);
    }

    // Initialize USB for COMM with Raspberry Pi
    Serial.begin(115200);

    motorX.begin();  motorX.setMaxSpeed(MaxSpeed); motorX.setAccel(Acceleration);
    motorY.begin();  motorY.setMaxSpeed(MaxSpeed); motorY.setAccel(Acceleration);

    pinMode(LED_BUILTIN, OUTPUT);

}


void loop() {

    RecieveGCode();

    /***************************************************/
    /*  SAF 014                                        */
    /***************************************************/
    if (!CheckBoundary()) {
        EnterFault(FaultCode::WorkspaceViolation);
    }

    //Log pin states
    for (int i = 0; i < numDigitalPins; i++) {
        Serial.print(digitalRead(digitalPins[i]));
        Serial.print(" ");
    }
    for (int i = 0; i < numAnalogPins; i++) {
        Serial.print(analogRead(analogPins[i]));
        Serial.print(" ");
    }

    Serial.println();
    delay(1000);

}

/***************************************************/
/*  FNC 001                                        */
/***************************************************/
void RecieveGCode() {
    // Check if the Pi has sent a new command
    if (Serial.available() > 0) {
        // Read the incoming string until the newline character
        String incomingData = Serial.readStringUntil('\n');
        
        // Parse out the comma-separated integers
        int commaIndex = incomingData.indexOf(',');
        if (commaIndex != -1) {
            String xString = incomingData.substring(0, commaIndex);
            String yString = incomingData.substring(commaIndex + 1);
            
            targetX = xString.toInt();
            targetY = yString.toInt();
            
            // Execute movement
            MoveToPosition(targetX, targetY);
            
            // Tell the Pi to send the next command.
            Serial.println("OK");
        }
    }
}

/***************************************************/
/*  FNC 002                                        */
/***************************************************/
void MoveToPosition(long tx, long ty) {
    // Reject movement when machine isn't running
    if (currentState != MachineState::Running) {
        return;
    }

    if (digitalRead(EStopPin) == HIGH) { // makes sure Estop isnt active regarless of machine state
        EnterFault(FaultCode::EmergencyStop);
        return;
    }

    if (motorX.isRunning() || motorY.isRunning()) { // makes sure neither motor is already running before giving commands
        return;
    }

    // Reject movement outside workspace
    if (!ValidPosition(tx, ty)) {
        return;
    }

    if (!positionReferenced) return; // pretty sure this just checks to see if the gantry knows where it is, if not then exist move function

    if (XStepsPerMM <= 0 || YStepsPerMM <= 0) {
        return;
    }

    // Loop continues until current position matches target position
    targetX = tx;
    targetY = ty;
    while (currentX != targetX || currentY != targetY) {
            
        // Read spark gap voltage
        int sparkVoltage = analogRead(SPARK_GAP_PIN);
        if(sparkVoltage < SHORT_CIRCUIT_THRESHOLD){
            // Backtrack
            int lastHead = (historyHead - 1 + HISTORY_SIZE) % HISTORY_SIZE;
            int lastDirX = -historyX[lastHead]; // Invert the last direction step
            int lastDirY = -historyY[lastHead];
            
            if (lastDirX != 0 || lastDirY != 0) {
                // Move backwards
                motorX.moveRelative(lastDirX);
                motorY.moveRelative(lastDirY);

                // Update physical state
                currentX = lastDirX;
                currentY = lastDirY;
                // TODO: update to glass scale readings

                // Rewind history pointer
                historyHead = lastHead;
            }
            
            delayMicroseconds(500); // Delay
            continue; // Skip forward execution loop entirely and sample voltage again

        }

        // Determine step direction
        int stepDirectionX = 0;
        int stepDirectionY = 0;
        
        if (currentX < targetX) stepDirectionX = 1;
        else if (currentX > targetX) stepDirectionX = -1;
        
        if (currentY < targetY) stepDirectionY = 1;
        else if (currentY > targetY) stepDirectionY = -1;

        // Record this step vector into our history loop before we take it
        historyX[historyHead] = stepDirectionX;
        historyY[historyHead] = stepDirectionY;
        historyHead = (historyHead + 1) % HISTORY_SIZE;

        // Instruct TeensyStep to move exactly 1 step relative to current position
        motorX.moveRelative(stepDirectionX);
        motorY.moveRelative(stepDirectionY);

        // Update physical coordinates forward
        currentX += stepDirectionX; // TODO: update to glass scale readings
        currentY += stepDirectionY;

        /***************************************************/
        /*  USR 004, NFN 007                               */
        /***************************************************/
        if (sparkVoltage > OPEN_CIRCUIT_THRESHOLD) {  // Adjust pacing speed based on how wide the gap is
            // Step forward rapidly to find the edge of the metal
            delayMicroseconds(100); 
        } else {
            // Maintain stable velocity
            delayMicroseconds(800); 
        }
    }
}

/***************************************************/
/*  SAF 001                                        */
/***************************************************/
bool StartMachine() {

    if (currentState != MachineState::Idle) return false;
    if (currentFault != FaultCode::None) return false;
    if (digitalRead(EStopPin) != LOW) return false;
    if (!positionReferenced) return false;

    digitalWrite(EnablePin, HIGH);

    /***************************************************/
    /*  INT 015, INT 013                               */
    /***************************************************/
    currentState = MachineState::Homing;
    MoveToHome();
    currentState = MachineState::Running;

    return true;
}

/***************************************************/
/*  SAF 002, FNC 004                               */
/***************************************************/
void MoveToHome() {
    motorX.moveTo(homeX);
    motorY.moveTo(homeY);
}

void StopMachine() {
    if (currentState != MachineState::Running) {
        return;
    }

    if (motorX.isRunning() || motorY.isRunning()) {
        positionReferenced = false;
    }

    motorX.stop();
    motorY.stop();

    currentState = MachineState::Stopping;
}

// converts milimeters of movement to steps, rounding to integer
int32_t mmToSteps(float distanceMM, float stepsPerMM) {
    float stepsNeeded = distanceMM * stepsPerMM;
    return lroundf(stepsNeeded);
}

// Fault / Error Handling Code
void EnterFault(FaultCode fault) {
    
    // declate machines state = Fault
    currentState = MachineState::Fault;
    currentFault = fault; // sets fault code to whatever was passed by enterFault function

    //force stop motors
    motorX.forceStop();
    motorY.forceStop();

    // disables motors for safety
    digitalWrite(EnablePin, LOW); // active high so low disables

    positionReferenced = false; // unvalidates the position reference due to potential drift during fault / estop
}

/***************************************************/
/*  SAF 017                                        */
/***************************************************/
void ResetFault() { // function to safely reset faults without rebooting
    if (currentState == MachineState::Fault &&
        digitalRead(EStopPin) == LOW) {

        currentState = MachineState::Idle;
        currentFault = FaultCode::None;
    }
}

// bool to check that we are within boundary conditions
bool ValidPosition(float x, float y) {
    return (x <= XMax && x >= XMin &&
    y <= YMax && y >= YMin);
}

bool CheckBoundary() {
    int32_t posX = motorX.currentPosition(); //TODO: change to glass scale reading
    int32_t posY = motorY.currentPosition();
    return ValidPosition(posX, posY);
}

/***************************************************/
/*  INT 017                                        */
/***************************************************/
void DisplayFault(FaultCode fault) { // displays the faults as a binary code via LEDs
    switch(fault){
        /***************************************************/
        /*  USR 003                                        */
        /***************************************************/
        case FaultCode::EmergencyStop:
            digitalWrite(faultPins[0], HIGH);
            digitalWrite(faultPins[1], HIGH);
            digitalWrite(faultPins[2], HIGH);
            break;
        case FaultCode::WorkspaceViolation:
            digitalWrite(faultPins[0], LOW);
            digitalWrite(faultPins[1], LOW);
            digitalWrite(faultPins[2], HIGH);
            break;
        case FaultCode::SensorFailure:
            digitalWrite(faultPins[0], LOW);
            digitalWrite(faultPins[1], HIGH);
            digitalWrite(faultPins[2], LOW);
            break;
        case FaultCode::MotorFailure:
            digitalWrite(faultPins[0], LOW);
            digitalWrite(faultPins[1], HIGH);
            digitalWrite(faultPins[2], HIGH);
            break;
        case FaultCode::SparkGapFailure:
            digitalWrite(faultPins[0], HIGH);
            digitalWrite(faultPins[1], LOW);
            digitalWrite(faultPins[2], LOW);
            break;
        case FaultCode::WireTensionFailure:
        case FaultCode::WireVoltageError:
            digitalWrite(faultPins[0], HIGH);
            digitalWrite(faultPins[1], LOW);
            digitalWrite(faultPins[2], HIGH);
            break;
        case FaultCode::InvalidGCode:
            digitalWrite(faultPins[0], HIGH);
            digitalWrite(faultPins[1], HIGH);
            digitalWrite(faultPins[2], LOW);
            break;
        
        default:
            break;
    }
}

