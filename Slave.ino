// slave.ino - Generic I2C sensor slave (simulate a sensor reading)
// Configure at top for each node before uploading.

#include <Wire.h>
#include <Arduino.h>

#define START_BYTE 0xAA
#define CMD_POLL   0x01
#define CMD_RESP   0x81

// Configure this slave's I2C address (7-bit) and sensor type:
#ifndef SLAVE_I2C_ADDR
  #define SLAVE_I2C_ADDR 9
#endif

// SENSOR_TYPE codes: 0x10 = temp, 0x11 = light, 0x12 = pot
#ifndef SENSOR_TYPE
  #define SENSOR_TYPE 0x10
#endif

const uint8_t ANS_MAX = 8;

volatile bool lastCommandValid = false;
volatile unsigned long lastCommandTime = 0;

// CRC8 routine (same as master's)
uint8_t crc8(const uint8_t *buf, uint8_t len) {
  uint8_t crc = 0x00;
  while (len--) {
    uint8_t extract = *buf++;
    for (uint8_t tempI = 8; tempI; tempI--) {
      uint8_t sum = (crc ^ extract) & 0x01;
      crc >>= 1;
      if (sum) crc ^= 0x8C;
      extract >>= 1;
    }
  }
  return crc;
}

// Simulate a sensor measurement (return int16_t value scaled by 10)
int16_t simulateSensorValue() {
  // Use a base value depending on sensor type for variety
  unsigned long tsec = millis() / 1000UL;
  if (SENSOR_TYPE == 0x10) {
    // Temperature around 23.0 - 28.9 deg (230 - 289)
    int base = 240 + ((int)(tsec + SLAVE_I2C_ADDR) % 50) - 10;
    return (int16_t)(base); // already in tenths (e.g., 243 -> 24.3)
  } else if (SENSOR_TYPE == 0x11) {
    // Light level 0 - 1000 (int16)
    int base = (int)((tsec * 7 + SLAVE_I2C_ADDR * 5) % 1001);
    return (int16_t)(base);
  } else { // 0x12 pot or generic
    int base = (int)((tsec * 3 + SLAVE_I2C_ADDR * 11) % 1024);
    return (int16_t)(base);
  }
}

// onReceive: read incoming packet and verify basic format & CRC
void receiveEvent(int howMany) {
  uint8_t buf[16];
  uint8_t idx = 0;
  while (Wire.available() && idx < sizeof(buf)) {
    buf[idx++] = Wire.read();
  }
  // Minimal validation: must be at least 5 bytes: START,id,cmd,len,crc
  if (idx >= 5 && buf[0] == START_BYTE) {
    uint8_t sid = buf[1];
    uint8_t cmd = buf[2];
    uint8_t plen = buf[3];
    // check length match
    if ((uint8_t)(4 + plen + 1) == idx) {
      // compute crc over sid..payload
      uint8_t crccalc = crc8(&buf[1], 3 + plen);
      uint8_t crcrecv = buf[4 + plen];
      if (crccalc == crcrecv) {
        // If this packet is a POLL for this slave (sid matches our address or is broadcast)
        if (cmd == CMD_POLL && (sid == SLAVE_I2C_ADDR || sid == 0x00)) {
          lastCommandValid = true;
          lastCommandTime = millis();
          // We don't need to take action now; onRequest will prepare response
        }
      }
    }
  }
}

// onRequest: master asked for data — compose response and send
void requestEvent() {
  // Create payload: [sensorType (1)][dataHigh(1)][dataLow(1)]
  int16_t val = simulateSensorValue();
  uint8_t payload[3];
  payload[0] = SENSOR_TYPE;
  payload[1] = (uint8_t)((val >> 8) & 0xFF);
  payload[2] = (uint8_t)(val & 0xFF);

  uint8_t plen = 3;
  uint8_t out[16];
  uint8_t pos = 0;
  out[pos++] = START_BYTE;
  out[pos++] = SLAVE_I2C_ADDR;
  out[pos++] = CMD_RESP;
  out[pos++] = plen;
  // copy payload
  for (uint8_t i = 0; i < plen; ++i) out[pos++] = payload[i];
  // compute crc over bytes [1 .. 3+plen]
  uint8_t crc = crc8(&out[1], 3 + plen);
  out[pos++] = crc;
  // send
  Wire.write(out, pos);
  // optional debug:
  // Serial.print("Sent response: "); for (uint8_t i=0;i<pos;i++){Serial.print(out[i], HEX); Serial.print(' ');} Serial.println();
}

void setup() {
  Wire.begin(SLAVE_I2C_ADDR);
  Wire.onReceive(receiveEvent);
  Wire.onRequest(requestEvent);
  Serial.begin(115200);
  Serial.print("I2C slave ready at addr ");
  Serial.println(SLAVE_I2C_ADDR);
}

void loop() {
  // nothing heavy in loop; we just simulate sensors in requestEvent.
  // But print occasional debug every ~5 seconds so you can see activity in Tinkercad.
  static unsigned long lastDbg = 0;
  if (millis() - lastDbg > 5000) {
    lastDbg = millis();
    int16_t vs = simulateSensorValue();
    if (SENSOR_TYPE == 0x10) {
      // temperature
      int whole = vs / 10;
      int dec = abs(vs % 10);
      Serial.print("Sim temp: "); Serial.print(whole); Serial.print('.'); Serial.println(dec);
    } else {
      Serial.print("Sim val: "); Serial.println(vs);
    }
  }
  delay(10);
}
