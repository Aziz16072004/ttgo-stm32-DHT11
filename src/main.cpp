#include <Arduino.h>
#include <lmic.h>
#include <hal/hal.h>
#include <SPI.h>
#include <Adafruit_Sensor.h>
#include <DHT.h>
#include <DHT_U.h>

// -------------------- DHT11 --------------------
#define DHTPIN 14
#define DHTTYPE DHT11
DHT dht(DHTPIN, DHTTYPE);

// -------------------- LoRa OTAA Keys --------------------
static const u1_t PROGMEM APPEUI[8] = {0x31, 0x12, 0x23, 0x31, 0x12, 0x23, 0x31, 0x12};
void os_getArtEui(u1_t *buf) { memcpy_P(buf, APPEUI, 8); }

static const u1_t PROGMEM DEVEUI[8] = {0xA2, 0x21, 0x07, 0xD0, 0x7E, 0xD5, 0xB3, 0x70};
void os_getDevEui(u1_t *buf) { memcpy_P(buf, DEVEUI, 8); }

static const u1_t PROGMEM APPKEY[16] = {0xA2, 0x2B, 0x37, 0x7A, 0x06, 0x4D, 0xBB, 0x4D, 0xFA, 0xEF, 0xDE, 0xDF, 0x93, 0x76, 0x15, 0x8B};
void os_getDevKey(u1_t *buf) { memcpy_P(buf, APPKEY, 16); }

// -------------------- LMIC & TX --------------------
static osjob_t sendjob;
const unsigned TX_INTERVAL = 30; // seconds

const lmic_pinmap lmic_pins = {
    .nss = 18,
    .rxtx = LMIC_UNUSED_PIN,
    .rst = 23,
    .dio = {26, 33, 32},
};

// -------------------- Payload Preparation --------------------
void preparePayload(uint8_t *payload)
{
  float h = dht.readHumidity();
  float t = dht.readTemperature();

  if (isnan(h) || isnan(t))
  {
    Serial.println("Failed to read from DHT sensor!");
    h = 0;
    t = 0;
  }

  int16_t humidity = h * 100;    // 2 bytes
  int16_t temperature = t * 100; // 2 bytes

  payload[0] = temperature >> 8;   // High byte
  payload[1] = temperature & 0xFF; // Low byte
  payload[2] = humidity >> 8;      // High byte
  payload[3] = humidity & 0xFF;    // Low byte

  // Debug print
  Serial.print("Temperature: ");
  Serial.println(t);
  Serial.print("Humidity: ");
  Serial.println(h);
}

// -------------------- LoRa Send --------------------
void do_send(osjob_t *j)
{
  if (LMIC.opmode & OP_TXRXPEND)
  {
    Serial.println(F("OP_TXRXPEND, not sending"));
  }
  else
  {
    uint8_t payload[4];
    preparePayload(payload);

    Serial.print("Payload hex: ");
    for (int i = 0; i < 4; i++)
    {
      if (payload[i] < 0x10)
        Serial.print('0');
      Serial.print(payload[i], HEX);
      Serial.print(' ');
    }
    Serial.println();

    LMIC_setTxData2(1, payload, sizeof(payload), 0);
  }
}

// -------------------- LoRa Events --------------------
void onEvent(ev_t ev)
{
  Serial.print(os_getTime());
  Serial.print(": ");
  switch (ev)
  {
  case EV_SCAN_TIMEOUT:
    Serial.println(F(" "));
    break;
  case EV_BEACON_FOUND:
    Serial.println(F("EV_BEACON_FOUND"));
    break;
  case EV_BEACON_MISSED:
    Serial.println(F("EV_BEACON_MISSED"));
    break;
  case EV_BEACON_TRACKED:
    Serial.println(F("EV_BEACON_TRACKED"));
    break;
  case EV_JOINING:
    Serial.println(F("EV_JOINING"));
    break;
  case EV_JOINED:
    Serial.println(F("EV_JOINED"));
    LMIC_setLinkCheckMode(0);
    break;
  case EV_RFU1:
    Serial.println(F("EV_RFU1"));
    break;
  case EV_JOIN_FAILED:
    Serial.println(F("EV_JOIN_FAILED"));
    break;
  case EV_REJOIN_FAILED:
    Serial.println(F("EV_REJOIN_FAILED"));
    break;
  case EV_TXCOMPLETE:
    Serial.println(F("EV_TXCOMPLETE"));
    if (LMIC.txrxFlags & TXRX_ACK)
      Serial.println(F("Received ack"));
    if (LMIC.dataLen)
      Serial.println(F("Received payload"));
    os_setTimedCallback(&sendjob, os_getTime() + sec2osticks(TX_INTERVAL), do_send);
    break;
  case EV_LOST_TSYNC:
    Serial.println(F("EV_LOST_TSYNC"));
    break;
  case EV_RESET:
    Serial.println(F("EV_RESET"));
    break;
  case EV_RXCOMPLETE:
    Serial.println(F("EV_RXCOMPLETE"));
    break;
  case EV_LINK_DEAD:
    Serial.println(F("EV_LINK_DEAD"));
    break;
  case EV_LINK_ALIVE:
    Serial.println(F("EV_LINK_ALIVE"));
    break;
  default:
    Serial.println(F("Unknown event"));
    break;
  }
}

// -------------------- Setup & Loop --------------------
void setup()
{
  Serial.begin(115200);
  while (!Serial)
    ;
  Serial.println(F("Démarrage..."));

  dht.begin();  // Init DHT
  os_init();    // Init LMIC
  LMIC_reset(); // Reset LMIC

  do_send(&sendjob); // Start first send
}

void loop()
{
  os_runloop_once();
}
