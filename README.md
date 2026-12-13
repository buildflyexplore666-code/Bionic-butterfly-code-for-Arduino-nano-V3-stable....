# Bionic-butterfly-code-for-Arduino-nano-V3-stable....
Bionic butterfly code for Arduino nano V3 

#include <Servo.h>

// Pins for left and right wing servos (PWM-capable pins on Arduino Nano)
const uint8_t LEFT_SERVO_PIN  = 9;
const uint8_t RIGHT_SERVO_PIN = 10;

// CRSF protocol constants
static const uint8_t CRSF_ADDRESS_FLIGHT_CONTROLLER = 0xC8;
static const uint8_t CRSF_FRAMETYPE_RC_CHANNELS_PACKED = 0x16;
static const uint8_t CRSF_MAX_PACKET_SIZE = 64;

// Servo angle limits (degrees) - adjust mechanically to avoid binding
const int SERVO_MIN_ANGLE = 25;
const int SERVO_MAX_ANGLE = 155;
const int SERVO_CENTER_ANGLE = 90;

// Flapping motion tuning
const unsigned long MIN_FLAP_PERIOD_MS = 140; // Faster flap at high throttle
const unsigned long MAX_FLAP_PERIOD_MS = 700; // Slower flap at low throttle
const int MAX_FLAP_AMPLITUDE_DEG = 55;
const int MAX_ROLL_OFFSET_DEG = 20;
const int MAX_PITCH_OFFSET_DEG = 15;

Servo leftServo;
Servo rightServo;

// Normalized RC channels (-1.0 to +1.0 for roll/pitch, 0.0 to +1.0 for throttle)
volatile float rollInput = 0.0f;
volatile float pitchInput = 0.0f;
volatile float throttleInput = 0.0f;
volatile unsigned long lastPacketMs = 0;

uint8_t crsfBuffer[CRSF_MAX_PACKET_SIZE];
uint8_t crsfIndex = 0;
uint8_t expectedFrameLength = 0;

float phaseRad = 0.0f;
unsigned long lastLoopMicros = 0;

// Standard DVB-S2 CRC8 used by CRSF frames (payload type + payload bytes)
uint8_t crsfCrc8(const uint8_t *data, uint8_t len) {
  uint8_t crc = 0;
  for (uint8_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t bit = 0; bit < 8; bit++) {
      if (crc & 0x80) {
        crc = (uint8_t)((crc << 1) ^ 0xD5);
      } else {
        crc = (uint8_t)(crc << 1);
      }
    }
  }
  return crc;
}

// Map CRSF 11-bit channel value (~172 to ~1811, center ~992) to [-1.0, 1.0]
float crsfToSignedNorm(uint16_t raw11) {
  const float center = 992.0f;
  const float halfSpan = 819.0f;
  float val = ((float)raw11 - center) / halfSpan;
  if (val < -1.0f) val = -1.0f;
  if (val > 1.0f)  val = 1.0f;
  if (fabs(val) < 0.03f) val = 0.0f; // Small deadband around center
  return val;
}

// Map CRSF 11-bit channel value (~172 to ~1811) to [0.0, 1.0]
float crsfToUnsignedNorm(uint16_t raw11) {
  const float minVal = 172.0f;
  const float maxVal = 1811.0f;
  float val = ((float)raw11 - minVal) / (maxVal - minVal);
  if (val < 0.0f) val = 0.0f;
  if (val > 1.0f) val = 1.0f;
  if (val < 0.04f) val = 0.0f; // Low-throttle cutoff deadband
  return val;
}

void parseChannelsPacket(const uint8_t *payload) {
  // Unpack 16 channels of 11 bits each (22 bytes total)
  uint16_t ch[16];
  ch[0]  = (uint16_t)(((payload[0]     ) | (payload[1] << 8)) & 0x07FF);
  ch[1]  = (uint16_t)(((payload[1] >> 3) | (payload[2] << 5)) & 0x07FF);
  ch[2]  = (uint16_t)(((payload[2] >> 6) | (payload[3] << 2) | (payload[4] << 10)) & 0x07FF);
  ch[3]  = (uint16_t)(((payload[4] >> 1) | (payload[5] << 7)) & 0x07FF);
  ch[4]  = (uint16_t)(((payload[5] >> 4) | (payload[6] << 4)) & 0x07FF);
  ch[5]  = (uint16_t)(((payload[6] >> 7) | (payload[7] << 1) | (payload[8] << 9)) & 0x07FF);
  ch[6]  = (uint16_t)(((payload[8] >> 2) | (payload[9] << 6)) & 0x07FF);
  ch[7]  = (uint16_t)(((payload[9] >> 5) | (payload[10] << 3)) & 0x07FF);

  rollInput     = crsfToSignedNorm(ch[0]);   // CH1: Roll / differential
  pitchInput    = crsfToSignedNorm(ch[1]);   // CH2: Pitch / center trim
  throttleInput = crsfToUnsignedNorm(ch[2]); // CH3: Throttle / flap drive

  lastPacketMs = millis();
}

void processCrsfByte(uint8_t b) {
  if (crsfIndex == 0) {
    if (b == CRSF_ADDRESS_FLIGHT_CONTROLLER || b == 0xEE || b == 0xEA) {
      crsfBuffer[crsfIndex++] = b;
      expectedFrameLength = 0;
    }
    return;
  }

  if (crsfIndex == 1) {
    // Length byte covers [type + payload + crc]
    if (b < 2 || b > (CRSF_MAX_PACKET_SIZE - 2)) {
      crsfIndex = 0;
      return;
    }
    crsfBuffer[crsfIndex++] = b;
    expectedFrameLength = (uint8_t)(b + 2); // address + length + [type..crc]
    return;
  }

  crsfBuffer[crsfIndex++] = b;

  if (crsfIndex == expectedFrameLength) {
    uint8_t frameType = crsfBuffer[2];
    uint8_t crcDataLen = (uint8_t)(expectedFrameLength - 3); // type + payload
    uint8_t receivedCrc = crsfBuffer[expectedFrameLength - 1];
    uint8_t computedCrc = crsfCrc8(&crsfBuffer[2], crcDataLen);

    if (receivedCrc == computedCrc && frameType == CRSF_FRAMETYPE_RC_CHANNELS_PACKED) {
      parseChannelsPacket(&crsfBuffer[3]);
    }

    crsfIndex = 0;
    expectedFrameLength = 0;
  }
}

int clampAngle(float angle) {
  if (angle < SERVO_MIN_ANGLE) return SERVO_MIN_ANGLE;
  if (angle > SERVO_MAX_ANGLE) return SERVO_MAX_ANGLE;
  return (int)(angle + 0.5f);
}

void setup() {
  Serial.begin(420000); // Standard CRSF baud rate (420000 bps)

  leftServo.attach(LEFT_SERVO_PIN);
  rightServo.attach(RIGHT_SERVO_PIN);

  leftServo.write(SERVO_CENTER_ANGLE);
  rightServo.write(SERVO_CENTER_ANGLE);

  lastLoopMicros = micros();
}

void loop() {
  while (Serial.available() > 0) {
    processCrsfByte((uint8_t)Serial.read());
  }

  unsigned long nowMicros = micros();
  float dtSec = (nowMicros - lastLoopMicros) / 1000000.0f;
  lastLoopMicros = nowMicros;
  if (dtSec <= 0.0f || dtSec > 0.1f) {
    dtSec = 0.01f;
  }

  // Failsafe: center wings if CRSF link is lost for more than 250 ms
  bool linkActive = (millis() - lastPacketMs) < 250;
  float activeThrottle = linkActive ? throttleInput : 0.0f;
  float activeRoll     = linkActive ? rollInput : 0.0f;
  float activePitch    = linkActive ? pitchInput : 0.0f;

  float leftAngleDeg = SERVO_CENTER_ANGLE;
  float rightAngleDeg = SERVO_CENTER_ANGLE;

  if (activeThrottle > 0.0f) {
    float periodMs = MAX_FLAP_PERIOD_MS - activeThrottle * (MAX_FLAP_PERIOD_MS - MIN_FLAP_PERIOD_MS);
    float freqHz = 1000.0f / periodMs;
    phaseRad += 2.0f * PI * freqHz * dtSec;
    if (phaseRad >= 2.0f * PI) {
      phaseRad -= 2.0f * PI;
    }

    float flapWave = sinf(phaseRad); // -1.0 to +1.0
    float amp = activeThrottle * MAX_FLAP_AMPLITUDE_DEG;
    float pitchOffset = activePitch * MAX_PITCH_OFFSET_DEG;
    float rollOffset = activeRoll * MAX_ROLL_OFFSET_DEG;

    // Mirrored left/right wing motion plus differential roll trim
    leftAngleDeg  = SERVO_CENTER_ANGLE + pitchOffset + (flapWave * amp) + rollOffset;
    rightAngleDeg = SERVO_CENTER_ANGLE + pitchOffset - (flapWave * amp) + rollOffset;
  } else {
    // Parked / glide trim position when throttle is zero
    phaseRad = 0.0f;
    leftAngleDeg  = SERVO_CENTER_ANGLE + (activePitch * MAX_PITCH_OFFSET_DEG) + (activeRoll * MAX_ROLL_OFFSET_DEG);
    rightAngleDeg = SERVO_CENTER_ANGLE + (activePitch * MAX_PITCH_OFFSET_DEG) - (activeRoll * MAX_ROLL_OFFSET_DEG);
  }

  leftServo.write(clampAngle(leftAngleDeg));
  rightServo.write(clampAngle(rightAngleDeg));
}
