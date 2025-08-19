// Master.ino - Multi-node I2C Sensor Hub Master
#include <Wire.h>

#define START_BYTE 0xAA
#define CMD_POLL   0x01
#define CMD_RESP   0x81

// Configure the slave I2C addresses present on the bus:
const uint8_t slaveAddrs[] = {8, 9, 10}; // change/add addresses as you deploy slaves
const uint8_t NUM_SLAVES = sizeof(slaveAddrs)/sizeof(slaveAddrs[0]);

const unsigned long POLL_INTERVAL_MS = 2000; // how often to poll all nodes
const uint8_t MAX_RESPONSE_LEN = 8; // max bytes we expect from slave
const uint8_t MAX_RETRIES = 3;
const unsigned long RESPONSE_DELAY_MS = 10; // small gap before requestFrom

unsigned long lastPollMillis = 0;

// CRC8 routine (polynomial 0x8C)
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

// send poll packet to a slave (no payload)
bool sendPoll(uint8_t slaveAddr) {
  uint8_t pkt[5];
  pkt[0] = START_BYTE;
  pkt[1] = slaveAddr;
  pkt[2] = CMD_POLL;
  pkt[3] = 0x00; // len = 0
  // CRC computed over SlaveID, CMD, LEN (pkt[1]..pkt[3])
  pkt[4] = crc8(&pkt[1], 3);

  Wire.beginTransmission(slaveAddr);
  // write from pkt[0] to pkt[4]
  Wire.write(pkt, 5);
  uint8_t r = Wire.endTransmission(); // returns 0 on success
  return (r == 0);
}

// parse response buffer; returns true if valid and fills out values
// format: [START][SlaveID][CMD_RESP][LEN][PAYLOAD...][CRC]
struct Parsed {
  bool ok;
  uint8_t slaveID;
  uint8_t sensorType;
  int16_t sensorValue; // value * 10
};
Parsed parseResponse(uint8_t *buf, uint8_t len) {
  Parsed p; p.ok = false; p.slaveID = 0; p.sensorType = 0; p.sensorValue = 0;
  if (len < 6) return p; // minimal length: start(1)+id(1)+cmd(1)+len(1)+payload(>=1)+crc(1)
  if (buf[0] != START_BYTE) return p;
  uint8_t slaveID = buf[1];
  uint8_t cmd = buf[2];
  uint8_t plen = buf[3];
  if (cmd != CMD_RESP) return p;
  if (4 + plen + 1 != len) return p; // 4 header bytes + payload + crc = len
  // compute crc over bytes [1..(3+plen)] => slaveID..payload
  uint8_t crccalc = crc8(&buf[1], 3 + plen);
  uint8_t crcrecv = buf[4 + plen];
  if (crccalc != crcrecv) return p;

  // parse payload
  if (plen >= 3) {
    uint8_t sensorType = buf[4];
    int16_t high = buf[5];
    int16_t low  = buf[6];
    int16_t value = (high << 8) | (low & 0xFF);
    p.ok = true;
    p.slaveID = slaveID;
    p.sensorType = sensorType;
    p.sensorValue = value;
  }
  return p;
}

bool pollNode(uint8_t slaveAddr, Parsed &outParsed) {
  for (uint8_t attempt = 0; attempt < MAX_RETRIES; ++attempt) {
    bool wroteOk = sendPoll(slaveAddr);
    if (!wroteOk) {
      // bus error when writing — try again
      delay(5);
      continue;
    }
    delay(RESPONSE_DELAY_MS); // give slave time to prepare response
    uint8_t rxBuf[16];
    uint8_t rxCount = 0;
    // Request bytes from slave
    Wire.requestFrom((int)slaveAddr, (int)MAX_RESPONSE_LEN);
    unsigned long tStart = millis();
    while (Wire.available() && rxCount < sizeof(rxBuf)) {
      rxBuf[rxCount++] = Wire.read();
      // small timeout guard to avoid hanging
      if (millis() - tStart > 50) break;
    }
    if (rxCount == 0) {
      // no response; retry
      delay(10);
      continue;
    }
    Parsed p = parseResponse(rxBuf, rxCount);
    if (p.ok) {
      outParsed = p;
      return true;
    } else {
      // invalid response; retry
      delay(10);
      continue;
    }
  }
  return false;
}

void setup() {
  Wire.begin(); // master
  Serial.begin(115200);
  Serial.println("I2C Multi-node Sensor Hub - Master");
  lastPollMillis = millis() - POLL_INTERVAL_MS; // poll immediately at start
}

void loop() {
  unsigned long now = millis();
  if (now - lastPollMillis >= POLL_INTERVAL_MS) {
    lastPollMillis = now;
    // hold array of node results
    struct NodeResult {
      uint8_t id;
      bool ok;
      uint8_t sensorType;
      int16_t sensorValue;
    };
    NodeResult results[NUM_SLAVES];

    for (uint8_t i = 0; i < NUM_SLAVES; ++i) {
      uint8_t addr = slaveAddrs[i];
      Parsed p;
      bool ok = pollNode(addr, p);
      results[i].id = addr;
      results[i].ok = ok;
      if (ok) {
        results[i].sensorType = p.sensorType;
        results[i].sensorValue = p.sensorValue;
      } else {
        results[i].sensorType = 0;
        results[i].sensorValue = 0;
      }
    }

    // Print aggregated JSON-like line:
    // {"time":12345678,"nodes":[{"id":8,"type":"temp","val":25.3},...]}
    char out[512];
    int pos = 0;
    pos += snprintf(out + pos, sizeof(out) - pos, "{\"time\":%lu,\"nodes\":[", now);
    for (uint8_t i = 0; i < NUM_SLAVES; ++i) {
      if (i) pos += snprintf(out + pos, sizeof(out) - pos, ",");
      NodeResult &nr = results[i];
      if (nr.ok) {
        const char *tn = "unknown";
        if (nr.sensorType == 0x10) tn = "temp";
        else if (nr.sensorType == 0x11) tn = "light";
        else if (nr.sensorType == 0x12) tn = "pot";
        // convert int *10 to float-like string with 1 decimal
        int v = nr.sensorValue;
        int sign = 0;
        if (v < 0) { sign = 1; v = -v; }
        int whole = v / 10;
        int dec = v % 10;
        if (sign)
          pos += snprintf(out + pos, sizeof(out) - pos,
                          "{\"id\":%u,\"type\":\"%s\",\"val\":-%d.%d}", nr.id, tn, whole, dec);
        else
          pos += snprintf(out + pos, sizeof(out) - pos,
                          "{\"id\":%u,\"type\":\"%s\",\"val\":%d.%d}", nr.id, tn, whole, dec);
      } else {
        pos += snprintf(out + pos, sizeof(out) - pos,
                        "{\"id\":%u,\"type\":\"%s\",\"val\":null}", nr.id, "offline");
      }
    }
    pos += snprintf(out + pos, sizeof(out) - pos, "]}");
    Serial.println(out);

    // Optionally print more verbose status for debugging
    for (uint8_t i = 0; i < NUM_SLAVES; ++i) {
      if (!results[i].ok) {
        Serial.print("Node "); Serial.print(results[i].id);
        Serial.println(" - NO VALID RESPONSE");
      }
    }
  }

  // small idle delay
  delay(5);
}
