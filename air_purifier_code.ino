#include <Wire.h>
#include "Adafruit_HTU21DF.h"
#include "Adafruit_PM25AQI.h"

// --- SENSOR OBJECTS ---
Adafruit_HTU21DF htu = Adafruit_HTU21DF();
HardwareSerial pmSerial(2); // Use UART2 (Pins 16 and 17)
Adafruit_PM25AQI aqi = Adafruit_PM25AQI();

void setup() {
  Serial.begin(115200);
  while (!Serial) delay(10);
  Serial.println("--- System Booting ---");

  // 1. Start Humidity Sensor
  if (!htu.begin()) {
    Serial.println("ERROR: Could not find HTU21D sensor!");
    while (1); 
  }
  Serial.println("HTU21D [OK]");

  // 2. Start Dust Sensor
  pmSerial.begin(9600, SERIAL_8N1, 16, 17); // RX=16, TX=17
  if (!aqi.begin_UART(&pmSerial)) {
    Serial.println("ERROR: Could not find PMS5003 sensor!");
    while (1) delay(10);
  }
  Serial.println("PMS5003 [OK]");
  
  Serial.println("--- System Ready ---");
  delay(1000);
}

void loop() {
  // --- READ HUMIDITY & TEMP ---
  float temp = htu.readTemperature();
  float hum = htu.readHumidity();
  
  // Fix the "blowing on the sensor" glitch
  if (hum > 100.0) { hum = 100.0; } 

  // --- READ DUST ---
  PM25_AQI_Data data;
  bool dustReadSuccess = aqi.read(&data);

  // --- PRINT EVERYTHING TO MONITOR ---
  Serial.println("=====================================");
  Serial.print("Temperature: "); Serial.print(temp); Serial.println(" °C");
  Serial.print("Humidity:    "); Serial.print(hum); Serial.println(" %");

  if (dustReadSuccess) {
    Serial.print("Dust PM2.5:  "); Serial.print(data.pm25_env); Serial.println(" ug/m3");
  } else {
    Serial.println("Dust PM2.5:  [Reading Error]");
  }
  Serial.println("=====================================\n");

  // Wait 2 seconds before the next reading
  delay(2000);
}