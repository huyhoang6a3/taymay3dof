#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define SERIAL_BAUD 115200
#define RX_BUFFER_SIZE 256
#define TX_BUFFER_SIZE 256
#define MAX_SERVOS 16
#define HARD_MIN_PULSE_US 500
#define HARD_MAX_PULSE_US 2500
#define DEFAULT_PWM_FREQ_HZ 50
#define MIN_PWM_FREQ_HZ 40
#define MAX_PWM_FREQ_HZ 400
#define INTERP_INTERVAL_MS 20UL
#define WATCHDOG_TIMEOUT_MS 5000UL
#define MAX_JOINT_NAME_LEN 16

struct ServoConfig {
    uint16_t minPulseUs;
    uint16_t maxPulseUs;
    uint16_t neutralPulseUs;
    float minAngleDeg;
    float maxAngleDeg;
    int8_t direction;
    char jointName[MAX_JOINT_NAME_LEN];
};

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

char rxBuffer[RX_BUFFER_SIZE];
size_t rxIndex = 0;
bool rxOverflow = false;

ServoConfig servoConfigs[MAX_SERVOS];
float currentPulseUs[MAX_SERVOS];
float startPulseUs[MAX_SERVOS];
float targetPulseUs[MAX_SERVOS];
bool channelMoving[MAX_SERVOS];
bool hasPulse[MAX_SERVOS];

uint16_t pwmFreqHz = DEFAULT_PWM_FREQ_HZ;
bool motionActive = false;
long activeCommandId = 0;
unsigned long motionStartMs = 0;
unsigned long motionDurationMs = 0;
unsigned long lastStepMs = 0;
unsigned long lastRxMs = 0;
bool watchdogTripped = false;

static const char* skipWhitespace(const char* ptr, const char* end) {
    while (ptr < end && (*ptr == ' ' || *ptr == '\t' || *ptr == '\r' || *ptr == '\n')) {
        ptr++;
    }
    return ptr;
}

static const char* skipJsonString(const char* ptr, const char* end) {
    if (ptr >= end || *ptr != '"') {
        return ptr;
    }
    ptr++;
    while (ptr < end) {
        if (*ptr == '\\' && (ptr + 1) < end) {
            ptr += 2;
            continue;
        }
        if (*ptr == '"') {
            return ptr + 1;
        }
        ptr++;
    }
    return end;
}

static const char* skipJsonValue(const char* ptr, const char* end) {
    ptr = skipWhitespace(ptr, end);
    if (ptr >= end) {
        return end;
    }
    if (*ptr == '"') {
        return skipJsonString(ptr, end);
    }
    if (*ptr == '{' || *ptr == '[') {
        char openCh = *ptr;
        char closeCh = (openCh == '{') ? '}' : ']';
        int depth = 0;
        while (ptr < end) {
            if (*ptr == '"') {
                ptr = skipJsonString(ptr, end);
                continue;
            }
            if (*ptr == openCh) {
                depth++;
            } else if (*ptr == closeCh) {
                depth--;
                if (depth == 0) {
                    return ptr + 1;
                }
            }
            ptr++;
        }
        return end;
    }
    while (ptr < end && *ptr != ',' && *ptr != '}' && *ptr != ']') {
        ptr++;
    }
    return ptr;
}

static bool findKeyInObject(
    const char* objStart,
    const char* objEnd,
    const char* targetKey,
    const char** outValPtr
) {
    const char* ptr = skipWhitespace(objStart, objEnd);
    if (ptr >= objEnd || *ptr != '{') {
        return false;
    }
    ptr++;
    size_t targetLen = strlen(targetKey);

    while (ptr < objEnd) {
        ptr = skipWhitespace(ptr, objEnd);
        if (ptr >= objEnd || *ptr == '}') {
            return false;
        }
        if (*ptr == ',') {
            ptr++;
            continue;
        }
        if (*ptr != '"') {
            return false;
        }
        const char* keyStart = ptr + 1;
        const char* afterKey = skipJsonString(ptr, objEnd);
        if (afterKey <= keyStart || *(afterKey - 1) != '"') {
            return false;
        }
        size_t keyLen = (size_t)((afterKey - 1) - keyStart);

        ptr = skipWhitespace(afterKey, objEnd);
        if (ptr >= objEnd || *ptr != ':') {
            return false;
        }
        ptr = skipWhitespace(ptr + 1, objEnd);

        if (keyLen == targetLen && strncmp(keyStart, targetKey, targetLen) == 0) {
            *outValPtr = ptr;
            return true;
        }
        ptr = skipJsonValue(ptr, objEnd);
    }
    return false;
}

static bool parseStrictLong(const char* ptr, long* outVal) {
    if (ptr == NULL) {
        return false;
    }
    if (*ptr != '-' && !isdigit((unsigned char)*ptr)) {
        return false;
    }
    char* endPtr = NULL;
    long val = strtol(ptr, &endPtr, 10);
    if (endPtr == ptr) {
        return false;
    }
    if (*endPtr == '.' || *endPtr == 'e' || *endPtr == 'E') {
        return false;
    }
    *outVal = val;
    return true;
}

static bool parseStrictFloat(const char* ptr, float* outVal) {
    if (ptr == NULL) {
        return false;
    }
    if (strncasecmp(ptr, "nan", 3) == 0 ||
        strncasecmp(ptr, "inf", 3) == 0 ||
        strncasecmp(ptr, "-inf", 4) == 0 ||
        strncasecmp(ptr, "+inf", 4) == 0) {
        return false;
    }
    if (*ptr != '-' && *ptr != '+' && !isdigit((unsigned char)*ptr)) {
        return false;
    }
    char* endPtr = NULL;
    double val = strtod(ptr, &endPtr);
    if (endPtr == ptr || isnan(val) || isinf(val)) {
        return false;
    }
    *outVal = (float)val;
    return true;
}

static bool parseStrictString(const char* ptr, char* outBuf, size_t maxLen) {
    if (ptr == NULL || *ptr != '"' || maxLen == 0) {
        return false;
    }
    ptr++;
    size_t idx = 0;
    while (*ptr != '\0') {
        if (*ptr == '\\' && *(ptr + 1) != '\0') {
            ptr++;
        } else if (*ptr == '"') {
            outBuf[idx] = '\0';
            return true;
        }
        if (idx + 1 >= maxLen) {
            return false;
        }
        outBuf[idx++] = *ptr++;
    }
    return false;
}

static bool findObjectBounds(
    const char* valPtr,
    const char** outStart,
    const char** outEnd
) {
    if (valPtr == NULL || *valPtr != '{') {
        return false;
    }
    const char* ptr = valPtr;
    int depth = 0;
    while (*ptr != '\0') {
        if (*ptr == '"') {
            ptr++;
            while (*ptr != '\0') {
                if (*ptr == '\\' && *(ptr + 1) != '\0') {
                    ptr += 2;
                    continue;
                }
                if (*ptr == '"') {
                    ptr++;
                    break;
                }
                ptr++;
            }
            continue;
        }
        if (*ptr == '{') {
            depth++;
        } else if (*ptr == '}') {
            depth--;
            if (depth == 0) {
                *outStart = valPtr;
                *outEnd = ptr + 1;
                return true;
            }
        }
        ptr++;
    }
    return false;
}

static void sendResponse(long cmdId, const char* status, const char* message) {
    char txBuffer[TX_BUFFER_SIZE];
    snprintf(
        txBuffer,
        sizeof(txBuffer),
        "{\"id\":%ld,\"status\":\"%s\",\"message\":\"%s\"}",
        cmdId,
        status,
        message
    );
    Serial.print(txBuffer);
    Serial.print('\n');
}

static uint16_t clampPulseUs(uint8_t ch, float pulseUs) {
    long rounded = (long)(pulseUs + 0.5f);
    if (rounded < HARD_MIN_PULSE_US) {
        rounded = HARD_MIN_PULSE_US;
    }
    if (rounded > HARD_MAX_PULSE_US) {
        rounded = HARD_MAX_PULSE_US;
    }
    if (rounded < (long)servoConfigs[ch].minPulseUs) {
        rounded = (long)servoConfigs[ch].minPulseUs;
    }
    if (rounded > (long)servoConfigs[ch].maxPulseUs) {
        rounded = (long)servoConfigs[ch].maxPulseUs;
    }
    return (uint16_t)rounded;
}

static uint16_t pulseUsToTicks(uint16_t pulseUs) {
    float periodUs = 1000000.0f / (float)pwmFreqHz;
    float ticks = ((float)pulseUs * 4096.0f) / periodUs;
    long rounded = (long)(ticks + 0.5f);
    if (rounded < 0) {
        rounded = 0;
    }
    if (rounded > 4095) {
        rounded = 4095;
    }
    return (uint16_t)rounded;
}

static void writeServoPulse(uint8_t ch, float pulseUs) {
    if (ch >= MAX_SERVOS) {
        return;
    }
    uint16_t clamped = clampPulseUs(ch, pulseUs);
    uint16_t ticks = pulseUsToTicks(clamped);
    pwm.setPWM(ch, 0, ticks);
    currentPulseUs[ch] = (float)clamped;
    hasPulse[ch] = true;
}

static void disableChannelPwm(uint8_t ch) {
    if (ch >= MAX_SERVOS) {
        return;
    }
    pwm.setPWM(ch, 0, 4096);
    channelMoving[ch] = false;
    hasPulse[ch] = false;
}

static void holdAllActiveServos() {
    motionActive = false;
    activeCommandId = 0;
    for (uint8_t ch = 0; ch < MAX_SERVOS; ch++) {
        channelMoving[ch] = false;
        if (hasPulse[ch]) {
            startPulseUs[ch] = currentPulseUs[ch];
            targetPulseUs[ch] = currentPulseUs[ch];
            writeServoPulse(ch, currentPulseUs[ch]);
        }
    }
}

static int findChannelByJointName(const char* jointName) {
    for (uint8_t ch = 0; ch < MAX_SERVOS; ch++) {
        if (servoConfigs[ch].jointName[0] != '\0' &&
            strcmp(servoConfigs[ch].jointName, jointName) == 0) {
            return (int)ch;
        }
    }
    return -1;
}

static float angleToPulseUs(uint8_t ch, float angleDeg) {
    float minA = servoConfigs[ch].minAngleDeg;
    float maxA = servoConfigs[ch].maxAngleDeg;
    float span = maxA - minA;
    float ratio = (span > 0.0f) ? ((angleDeg - minA) / span) : 0.5f;
    if (ratio < 0.0f) {
        ratio = 0.0f;
    }
    if (ratio > 1.0f) {
        ratio = 1.0f;
    }
    if (servoConfigs[ch].direction < 0) {
        ratio = 1.0f - ratio;
    }
    float rawPulse = (float)servoConfigs[ch].minPulseUs +
        ratio * (float)(servoConfigs[ch].maxPulseUs - servoConfigs[ch].minPulseUs);
    return (float)clampPulseUs(ch, rawPulse);
}

static void handleStopCommand(long cmdId) {
    holdAllActiveServos();
    sendResponse(cmdId, "STOPPED", "Motion stopped, PWM held");
}

static void handlePingCommand(long cmdId) {
    sendResponse(cmdId, "COMPLETED", "PONG");
}

static void handleGetStatusCommand(long cmdId) {
    char txBuffer[TX_BUFFER_SIZE];
    snprintf(
        txBuffer,
        sizeof(txBuffer),
        "{\"id\":%ld,\"status\":\"COMPLETED\",\"message\":\"OK\",\"moving\":%s,\"watchdog\":%s,\"freq\":%u}",
        cmdId,
        motionActive ? "true" : "false",
        watchdogTripped ? "true" : "false",
        (unsigned int)pwmFreqHz
    );
    Serial.print(txBuffer);
    Serial.print('\n');
}

static void handleDisablePwmCommand(long cmdId, const char* objStart, const char* objEnd) {
    const char* chVal = NULL;
    motionActive = false;
    activeCommandId = 0;

    if (findKeyInObject(objStart, objEnd, "channel", &chVal)) {
        long ch = -1;
        if (!parseStrictLong(chVal, &ch) || ch < 0 || ch >= MAX_SERVOS) {
            sendResponse(cmdId, "REJECTED", "Invalid channel for DISABLE_PWM");
            return;
        }
        disableChannelPwm((uint8_t)ch);
        sendResponse(cmdId, "COMPLETED", "Channel PWM disabled");
        return;
    }

    for (uint8_t ch = 0; ch < MAX_SERVOS; ch++) {
        disableChannelPwm(ch);
    }
    sendResponse(cmdId, "COMPLETED", "All PWM channels disabled");
}

static void handleSetServoPulseCommand(long cmdId, const char* objStart, const char* objEnd) {
    const char* chVal = NULL;
    const char* pulseVal = NULL;
    if (!findKeyInObject(objStart, objEnd, "channel", &chVal) ||
        !findKeyInObject(objStart, objEnd, "pulse_us", &pulseVal)) {
        sendResponse(cmdId, "REJECTED", "Missing channel or pulse_us");
        return;
    }

    long ch = -1;
    long pulse = -1;
    if (!parseStrictLong(chVal, &ch) || ch < 0 || ch >= MAX_SERVOS) {
        sendResponse(cmdId, "REJECTED", "Channel out of range");
        return;
    }
    if (!parseStrictLong(pulseVal, &pulse) ||
        pulse < HARD_MIN_PULSE_US ||
        pulse > HARD_MAX_PULSE_US) {
        sendResponse(cmdId, "REJECTED", "pulse_us out of hard bounds");
        return;
    }

    motionActive = false;
    activeCommandId = 0;
    for (uint8_t i = 0; i < MAX_SERVOS; i++) {
        channelMoving[i] = false;
    }

    writeServoPulse((uint8_t)ch, (float)pulse);
    startPulseUs[ch] = currentPulseUs[ch];
    targetPulseUs[ch] = currentPulseUs[ch];
    sendResponse(cmdId, "COMPLETED", "Servo pulse updated");
}

static void handleConfigServoCommand(long cmdId, const char* objStart, const char* objEnd) {
    const char* chVal = NULL;
    if (!findKeyInObject(objStart, objEnd, "channel", &chVal)) {
        sendResponse(cmdId, "REJECTED", "Missing channel");
        return;
    }
    long ch = -1;
    if (!parseStrictLong(chVal, &ch) || ch < 0 || ch >= MAX_SERVOS) {
        sendResponse(cmdId, "REJECTED", "Channel out of range");
        return;
    }

    ServoConfig nextCfg = servoConfigs[ch];
    const char* valPtr = NULL;

    if (findKeyInObject(objStart, objEnd, "min_pulse_us", &valPtr)) {
        long minP = 0;
        if (!parseStrictLong(valPtr, &minP) ||
            minP < HARD_MIN_PULSE_US ||
            minP > HARD_MAX_PULSE_US) {
            sendResponse(cmdId, "REJECTED", "Invalid min_pulse_us");
            return;
        }
        nextCfg.minPulseUs = (uint16_t)minP;
    }

    if (findKeyInObject(objStart, objEnd, "max_pulse_us", &valPtr)) {
        long maxP = 0;
        if (!parseStrictLong(valPtr, &maxP) ||
            maxP < HARD_MIN_PULSE_US ||
            maxP > HARD_MAX_PULSE_US) {
            sendResponse(cmdId, "REJECTED", "Invalid max_pulse_us");
            return;
        }
        nextCfg.maxPulseUs = (uint16_t)maxP;
    }

    if (nextCfg.minPulseUs >= nextCfg.maxPulseUs) {
        sendResponse(cmdId, "REJECTED", "min_pulse_us must be less than max_pulse_us");
        return;
    }

    if (findKeyInObject(objStart, objEnd, "neutral_pulse_us", &valPtr)) {
        long neuP = 0;
        if (!parseStrictLong(valPtr, &neuP) ||
            neuP < (long)nextCfg.minPulseUs ||
            neuP > (long)nextCfg.maxPulseUs) {
            sendResponse(cmdId, "REJECTED", "Invalid neutral_pulse_us");
            return;
        }
        nextCfg.neutralPulseUs = (uint16_t)neuP;
    }

    if (findKeyInObject(objStart, objEnd, "min_angle_deg", &valPtr)) {
        float minA = 0.0f;
        if (!parseStrictFloat(valPtr, &minA) || minA < -360.0f || minA > 360.0f) {
            sendResponse(cmdId, "REJECTED", "Invalid min_angle_deg");
            return;
        }
        nextCfg.minAngleDeg = minA;
    }

    if (findKeyInObject(objStart, objEnd, "max_angle_deg", &valPtr)) {
        float maxA = 0.0f;
        if (!parseStrictFloat(valPtr, &maxA) || maxA < -360.0f || maxA > 360.0f) {
            sendResponse(cmdId, "REJECTED", "Invalid max_angle_deg");
            return;
        }
        nextCfg.maxAngleDeg = maxA;
    }

    if (nextCfg.minAngleDeg >= nextCfg.maxAngleDeg) {
        sendResponse(cmdId, "REJECTED", "min_angle_deg must be less than max_angle_deg");
        return;
    }

    if (findKeyInObject(objStart, objEnd, "direction", &valPtr)) {
        long dir = 0;
        if (!parseStrictLong(valPtr, &dir) || (dir != 1 && dir != -1)) {
            sendResponse(cmdId, "REJECTED", "direction must be 1 or -1");
            return;
        }
        nextCfg.direction = (int8_t)dir;
    }

    if (findKeyInObject(objStart, objEnd, "joint", &valPtr)) {
        char jBuf[MAX_JOINT_NAME_LEN];
        if (!parseStrictString(valPtr, jBuf, sizeof(jBuf)) || jBuf[0] == '\0') {
            sendResponse(cmdId, "REJECTED", "Invalid joint name");
            return;
        }
        strncpy(nextCfg.jointName, jBuf, sizeof(nextCfg.jointName) - 1);
        nextCfg.jointName[sizeof(nextCfg.jointName) - 1] = '\0';
    }

    if (findKeyInObject(objStart, objEnd, "pwm_freq_hz", &valPtr)) {
        long freq = 0;
        if (!parseStrictLong(valPtr, &freq) ||
            freq < MIN_PWM_FREQ_HZ ||
            freq > MAX_PWM_FREQ_HZ) {
            sendResponse(cmdId, "REJECTED", "Invalid pwm_freq_hz");
            return;
        }
        pwmFreqHz = (uint16_t)freq;
        pwm.setPWMFreq(pwmFreqHz);
    }

    servoConfigs[ch] = nextCfg;
    sendResponse(cmdId, "COMPLETED", "Servo configured");
}

static void handleMoveJointCommand(long cmdId, const char* objStart, const char* objEnd) {
    const char* speedVal = NULL;
    const char* anglesVal = NULL;
    if (!findKeyInObject(objStart, objEnd, "speed", &speedVal) ||
        !findKeyInObject(objStart, objEnd, "angles", &anglesVal)) {
        sendResponse(cmdId, "REJECTED", "Missing angles or speed");
        return;
    }

    float speed = 0.0f;
    if (!parseStrictFloat(speedVal, &speed) || speed <= 0.0f || speed > 1000.0f) {
        sendResponse(cmdId, "REJECTED", "Invalid speed");
        return;
    }

    const char* angStart = NULL;
    const char* angEnd = NULL;
    if (!findObjectBounds(anglesVal, &angStart, &angEnd)) {
        sendResponse(cmdId, "REJECTED", "angles must be a JSON object");
        return;
    }

    float stagedTargets[MAX_SERVOS];
    bool stagedFlags[MAX_SERVOS];
    for (uint8_t i = 0; i < MAX_SERVOS; i++) {
        stagedTargets[i] = 0.0f;
        stagedFlags[i] = false;
    }

    uint8_t count = 0;
    const char* ptr = skipWhitespace(angStart + 1, angEnd);
    while (ptr < angEnd) {
        if (*ptr == '}') {
            break;
        }
        if (*ptr == ',') {
            ptr = skipWhitespace(ptr + 1, angEnd);
            continue;
        }
        if (*ptr != '"') {
            sendResponse(cmdId, "ERROR", "Malformed angles object");
            return;
        }
        char jointBuf[MAX_JOINT_NAME_LEN];
        if (!parseStrictString(ptr, jointBuf, sizeof(jointBuf))) {
            sendResponse(cmdId, "REJECTED", "Invalid joint key");
            return;
        }
        ptr = skipJsonString(ptr, angEnd);
        ptr = skipWhitespace(ptr, angEnd);
        if (ptr >= angEnd || *ptr != ':') {
            sendResponse(cmdId, "ERROR", "Malformed angles entry");
            return;
        }
        ptr = skipWhitespace(ptr + 1, angEnd);

        float angleDeg = 0.0f;
        if (!parseStrictFloat(ptr, &angleDeg)) {
            sendResponse(cmdId, "REJECTED", "Non-finite or invalid joint angle");
            return;
        }

        int ch = findChannelByJointName(jointBuf);
        if (ch < 0) {
            sendResponse(cmdId, "REJECTED", "Unknown joint name");
            return;
        }
        if (angleDeg < servoConfigs[ch].minAngleDeg ||
            angleDeg > servoConfigs[ch].maxAngleDeg) {
            sendResponse(cmdId, "REJECTED", "Joint angle outside configured limits");
            return;
        }

        stagedTargets[ch] = angleToPulseUs((uint8_t)ch, angleDeg);
        stagedFlags[ch] = true;
        count++;

        ptr = skipJsonValue(ptr, angEnd);
        ptr = skipWhitespace(ptr, angEnd);
    }

    if (count == 0) {
        sendResponse(cmdId, "REJECTED", "Empty angles object");
        return;
    }

    float maxDeltaUs = 0.0f;
    for (uint8_t ch = 0; ch < MAX_SERVOS; ch++) {
        channelMoving[ch] = stagedFlags[ch];
        if (stagedFlags[ch]) {
            if (!hasPulse[ch]) {
                currentPulseUs[ch] = stagedTargets[ch];
                writeServoPulse(ch, stagedTargets[ch]);
            }
            startPulseUs[ch] = currentPulseUs[ch];
            targetPulseUs[ch] = stagedTargets[ch];
            float delta = fabsf(targetPulseUs[ch] - startPulseUs[ch]);
            if (delta > maxDeltaUs) {
                maxDeltaUs = delta;
            }
        }
    }

    float speedUsPerSec = speed * 11.0f;
    if (speedUsPerSec < 50.0f) {
        speedUsPerSec = 50.0f;
    }
    unsigned long durationMs = (unsigned long)((maxDeltaUs / speedUsPerSec) * 1000.0f);
    if (durationMs < INTERP_INTERVAL_MS && maxDeltaUs > 0.5f) {
        durationMs = INTERP_INTERVAL_MS;
    }

    activeCommandId = cmdId;
    motionStartMs = millis();
    lastStepMs = motionStartMs;
    motionDurationMs = durationMs;
    motionActive = true;
    sendResponse(cmdId, "ACCEPTED", "Move accepted");
}

static void handleCommandLine(const char* line) {
    const char* lineStart = skipWhitespace(line, line + strlen(line));
    const char* lineEnd = line + strlen(line);
    if (lineStart >= lineEnd) {
        return;
    }

    const char* objStart = NULL;
    const char* objEnd = NULL;
    if (!findObjectBounds(lineStart, &objStart, &objEnd)) {
        sendResponse(0, "ERROR", "Malformed JSON object");
        return;
    }

    const char* idVal = NULL;
    const char* cmdVal = NULL;
    if (!findKeyInObject(objStart, objEnd, "id", &idVal) ||
        !findKeyInObject(objStart, objEnd, "command", &cmdVal)) {
        sendResponse(0, "ERROR", "Missing id or command");
        return;
    }

    long cmdId = 0;
    if (!parseStrictLong(idVal, &cmdId) || cmdId <= 0) {
        sendResponse(0, "ERROR", "Invalid command id");
        return;
    }

    char cmdName[24];
    if (!parseStrictString(cmdVal, cmdName, sizeof(cmdName))) {
        sendResponse(cmdId, "ERROR", "Invalid command string");
        return;
    }

    lastRxMs = millis();
    watchdogTripped = false;

    if (strcmp(cmdName, "STOP") == 0) {
        handleStopCommand(cmdId);
    } else if (strcmp(cmdName, "PING") == 0) {
        handlePingCommand(cmdId);
    } else if (strcmp(cmdName, "GET_STATUS") == 0) {
        handleGetStatusCommand(cmdId);
    } else if (strcmp(cmdName, "MOVE_JOINT") == 0) {
        handleMoveJointCommand(cmdId, objStart, objEnd);
    } else if (strcmp(cmdName, "SET_SERVO_PULSE") == 0) {
        handleSetServoPulseCommand(cmdId, objStart, objEnd);
    } else if (strcmp(cmdName, "DISABLE_PWM") == 0) {
        handleDisablePwmCommand(cmdId, objStart, objEnd);
    } else if (strcmp(cmdName, "CONFIG_SERVO") == 0) {
        handleConfigServoCommand(cmdId, objStart, objEnd);
    } else {
        sendResponse(cmdId, "REJECTED", "Unknown command");
    }
}

static void processSerialInput() {
    while (Serial.available() > 0) {
        int raw = Serial.read();
        if (raw < 0) {
            break;
        }
        char ch = (char)raw;
        if (ch == '\r') {
            continue;
        }
        if (ch == '\n') {
            if (rxOverflow) {
                rxOverflow = false;
                rxIndex = 0;
                sendResponse(0, "ERROR", "Packet exceeds 256 bytes");
            } else {
                rxBuffer[rxIndex] = '\0';
                rxIndex = 0;
                handleCommandLine(rxBuffer);
            }
            continue;
        }
        if (rxOverflow) {
            continue;
        }
        if (rxIndex >= (RX_BUFFER_SIZE - 1)) {
            rxOverflow = true;
            continue;
        }
        rxBuffer[rxIndex++] = ch;
    }
}

static void updateMotionInterpolation() {
    if (!motionActive) {
        return;
    }
    unsigned long now = millis();
    if ((unsigned long)(now - lastStepMs) < INTERP_INTERVAL_MS &&
        (unsigned long)(now - motionStartMs) < motionDurationMs) {
        return;
    }
    lastStepMs = now;

    float t = 1.0f;
    if (motionDurationMs > 0) {
        unsigned long elapsed = (unsigned long)(now - motionStartMs);
        t = (float)elapsed / (float)motionDurationMs;
        if (t > 1.0f) {
            t = 1.0f;
        }
    }

    for (uint8_t ch = 0; ch < MAX_SERVOS; ch++) {
        if (channelMoving[ch]) {
            float nextPulse = startPulseUs[ch] + (targetPulseUs[ch] - startPulseUs[ch]) * t;
            writeServoPulse(ch, nextPulse);
        }
    }

    if (t >= 1.0f) {
        long finishedId = activeCommandId;
        motionActive = false;
        activeCommandId = 0;
        for (uint8_t ch = 0; ch < MAX_SERVOS; ch++) {
            channelMoving[ch] = false;
        }
        sendResponse(finishedId, "COMPLETED", "Move completed");
    }
}

static void checkWatchdog() {
    if (!motionActive) {
        return;
    }
    unsigned long now = millis();
    if ((unsigned long)(now - lastRxMs) > WATCHDOG_TIMEOUT_MS) {
        holdAllActiveServos();
        watchdogTripped = true;
        sendResponse(0, "STOPPED", "Watchdog timeout: motion halted, PWM held");
    }
}

void setup() {
    Serial.begin(SERIAL_BAUD);
    Wire.begin();
    pwm.begin();
    pwm.setPWMFreq(pwmFreqHz);

    for (uint8_t ch = 0; ch < MAX_SERVOS; ch++) {
        servoConfigs[ch].minPulseUs = HARD_MIN_PULSE_US;
        servoConfigs[ch].maxPulseUs = HARD_MAX_PULSE_US;
        servoConfigs[ch].neutralPulseUs = 1500;
        servoConfigs[ch].minAngleDeg = 0.0f;
        servoConfigs[ch].maxAngleDeg = 180.0f;
        servoConfigs[ch].direction = 1;
        servoConfigs[ch].jointName[0] = '\0';
        currentPulseUs[ch] = 1500.0f;
        startPulseUs[ch] = 1500.0f;
        targetPulseUs[ch] = 1500.0f;
        channelMoving[ch] = false;
        hasPulse[ch] = false;
    }

    strncpy(servoConfigs[0].jointName, "base", MAX_JOINT_NAME_LEN - 1);
    strncpy(servoConfigs[1].jointName, "shoulder", MAX_JOINT_NAME_LEN - 1);
    strncpy(servoConfigs[2].jointName, "elbow", MAX_JOINT_NAME_LEN - 1);
    strncpy(servoConfigs[3].jointName, "gripper", MAX_JOINT_NAME_LEN - 1);

    lastRxMs = millis();
}

void loop() {
    processSerialInput();
    updateMotionInterpolation();
    checkWatchdog();
}
