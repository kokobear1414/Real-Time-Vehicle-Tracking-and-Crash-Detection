  #include <WiFi.h>
  #include <HTTPClient.h>
  #include <TinyGPS++.h>
  #include <HardwareSerial.h>
  #include <Wire.h>
  #include <MPU6050.h>

  // wifi + geolinker stuff is in secrets.h so the password doesn't end up on github
  // (copy secrets.example.h -> secrets.h and put your own details in)
  #include "secrets.h"

  // hardware
  HardwareSerial GPSSerial(2); // GPS is on UART2
  TinyGPSPlus gps;
  MPU6050 mpu;

  // last position + time, used to work out speed
  float prevLat = 0, prevLng = 0;
  unsigned long prevTime = 0;

  // distance between two GPS points (haversine) divided by time = speed in km/h
  float calculateSpeed(float lat1, float lon1, float lat2, float lon2, float timeSeconds) {
    if (timeSeconds <= 0) return 0;
    const float R = 6371.0; // earth radius in km
    float dLat = radians(lat2 - lat1);
    float dLon = radians(lon2 - lon1);
    float a = sin(dLat/2)*sin(dLat/2) + cos(radians(lat1))*cos(radians(lat2))*sin(dLon/2)*sin(dLon/2);
    float c = 2*atan2(sqrt(a), sqrt(1-a));
    float distance = R * c; // in km
    return distance / (timeSeconds / 3600.0); // convert to km/h
  }

  // under 3 km/h counts as stopped (GPS drifts a bit), over 50 is overspeed
  String speedText(float speed) {
    if (speed < 3.0) return "Not Moving";
    else if (speed <= 50.0) return "Normal";
    else return "OverSpeed";
  }

  // if any axis jumps too much it's probably a crash
  // z is compared against 9.8 because gravity is always pulling on it
  String statusText(float ax, float ay, float az) {
    float threshold = 5.0; // tweak this if it triggers too easily
    if (abs(ax) > threshold || abs(ay) > threshold || abs(az - 9.8) > threshold) return "Crash";
    return "Normal";
  }

  void setup() {
    Serial.begin(115200);

    // start the GPS module
    GPSSerial.begin(9600, SERIAL_8N1, 16, 17); // RX = 16, TX = 17

    // MPU6050 on SDA 21 / SCL 22
    Wire.begin(21, 22);
    mpu.initialize();

    if (mpu.testConnection()) {
      Serial.println("MPU6050 connected");
    } else {
      Serial.println("MPU6050 connection failed!");
    }

    // keep trying until wifi connects
    WiFi.begin(ssid, password);
    Serial.print("Connecting to Wi-Fi");
    while (WiFi.status() != WL_CONNECTED) {
      delay(500);
      Serial.print(".");
    }
    Serial.println("\nWi-Fi connected!");
  }

  void loop() {
    // feed whatever the GPS sent into TinyGPS
    while (GPSSerial.available() > 0) gps.encode(GPSSerial.read());

    // no GPS fix yet? just use a default location for now
    float lat = gps.location.isValid() ? gps.location.lat() : 2.989945;
    float lng = gps.location.isValid() ? gps.location.lng() : 101.705803;

    // skip the speed calc on the first loop since there's no previous point yet
    unsigned long currentTime = millis();
    float speedKmh = 0;
    if (prevLat != 0 && prevLng != 0) {
      speedKmh = calculateSpeed(prevLat, prevLng, lat, lng, (currentTime - prevTime)/1000.0);
    }
    prevLat = lat;
    prevLng = lng;
    prevTime = currentTime;

    // read accelerometer and turn raw values into m/s^2 (16384 = 1g at the default range)
    int16_t ax_raw, ay_raw, az_raw;
    mpu.getAcceleration(&ax_raw, &ay_raw, &az_raw);
    float ax = ax_raw / 16384.0 * 9.8;
    float ay = ay_raw / 16384.0 * 9.8;
    float az = az_raw / 16384.0 * 9.8;

    String movingStatus = speedText(speedKmh);
    String crashStatus = statusText(ax, ay, az);

    // build the JSON by hand in the format geolinker wants
    String payload = "{";
    payload += "\"device_id\":\"BAS KTP/KPZ\",";
    payload += "\"timestamp\":[\"2026-01-10 12:00:00\"],"; // TODO: use the real time from GPS
    payload += "\"lat\":[" + String(lat,6) + "],";
    payload += "\"long\":[" + String(lng,6) + "],";
    payload += "\"payload\":[{";
    payload += "\"SpeedValue\":" + String(speedKmh,1) + ",";
    payload += "\"MovingStatus\":\"" + movingStatus + "\",";
    payload += "\"CrashStatus\":\"" + crashStatus + "\"";
    payload += "}]}";

    // print it out so I can check it in the serial monitor
    Serial.println("\n=== Payload to GeoLinker ===");
    Serial.println(payload);

    // send it to geolinker
    if (WiFi.status() == WL_CONNECTED) {
      HTTPClient http;
      http.begin(GEO_API_URL);
      http.addHeader("Content-Type", "application/json");
      http.addHeader("Authorization", GEO_API_KEY);

      int httpResponse = http.POST(payload);
      Serial.print("HTTP Response code: "); Serial.println(httpResponse);

      if(httpResponse > 0){
        String response = http.getString();
        Serial.println("Response: " + response);
      } else {
        Serial.println("Error sending POST");
      }
      http.end();
    }

    delay(5000); // wait 5s before sending again
  }
