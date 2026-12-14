// NEO-6M GPS example: TinyGPSPlus over SoftwareSerial
// GPS TX -> pin 4, GPS RX <- pin 3, PPS -> pin 2 (interrupt)

#include <TinyGPSPlus.h>
#include <SoftwareSerial.h>

const int RX_PIN = 4, TX_PIN = 3, PPS_PIN = 2;
const unsigned long GPS_BAUD = 9600;

TinyGPSPlus gps;
SoftwareSerial gpsSerial(RX_PIN, TX_PIN);
volatile unsigned long ppsCount = 0;

void onPps() { ppsCount++; }

void setup() {
  Serial.begin(115200);
  gpsSerial.begin(GPS_BAUD);
  pinMode(PPS_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(PPS_PIN), onPps, RISING);
  Serial.println(F("NEO-6M GPS with TinyGPSPlus"));
}

void printReport() {
  if (gps.time.isValid()) {
    char t[32];
    snprintf(t, sizeof t, "%04d-%02d-%02d %02d:%02d:%02d  ", gps.date.year(), gps.date.month(),
             gps.date.day(), gps.time.hour(), gps.time.minute(), gps.time.second());
    Serial.print(t);
  }
  if (gps.location.isValid() && gps.location.age() < 2000) {
    Serial.print(F("Lat "));     Serial.print(gps.location.lat(), 6);
    Serial.print(F("  Lon "));   Serial.print(gps.location.lng(), 6);
    Serial.print(F("  Alt "));   Serial.print(gps.altitude.meters(), 1);
    Serial.print(F(" m  Sats ")); Serial.print(gps.satellites.value());
    Serial.print(F("  HDOP "));  Serial.print(gps.hdop.hdop(), 2);
    Serial.print(F("  "));       Serial.print(gps.speed.kmph(), 1);
    Serial.print(F(" km/h  Course ")); Serial.print(gps.course.deg(), 1);
  } else {
    Serial.print(F("No fix"));
  }
  noInterrupts(); unsigned long pps = ppsCount; interrupts();
  Serial.print(F("  PPS "));  Serial.print(pps);
  Serial.print(F("  chars ")); Serial.print(gps.charsProcessed());
  Serial.print(F("  bad "));   Serial.println(gps.failedChecksum());
}

// The GPS sends a burst of sentences once a second. SoftwareSerial blocks
// interrupts while it receives, which slows Serial.print down, so printing
// in the middle of a burst can overflow its 64-byte buffer. Print in the
// quiet gap after each burst instead.
void loop() {
  static unsigned long lastChar = 0, lastReport = 0;
  static bool newData = false;

  while (gpsSerial.available()) {
    gps.encode(gpsSerial.read());
    lastChar = millis();
    newData = true;
  }

  if (newData && millis() - lastChar > 50) {
    newData = false;
    lastReport = millis();
    printReport();
  }

  if (millis() - lastReport > 3000) {
    lastReport = millis();
    Serial.println(F("No GPS data: check the wiring"));
  }
}
