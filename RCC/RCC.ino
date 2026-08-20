/*
 * RC Car – Arduino R4 WiFi
 * Wi-Fi: RC_Car / 12345678
 * IP: 192.168.4.1
 * Commands: /THR?value=xxx , /STR?value=xxx , /STOP , /SPIN
 */

#include <WiFiS3.h>

const char* ssid = "RC_Car";
const char* password = "12345678";

#define ENA 5
#define IN1 6
#define IN2 7
#define IN3 8
#define IN4 9
#define ENB 10

const int MIN_SPEED = 40;

// ----- Direction correction -----
const int INVERT_THROTTLE = 1;   // 1 = swap forward/reverse
const int INVERT_STEERING = 0;   // 0 = normal (left/right correct)

int throttle = 0;
int steering = 0;

WiFiServer server(80);

void setup() {
  Serial.begin(9600);
  pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);

  WiFi.beginAP(ssid, password);
  Serial.print("AP IP: ");
  Serial.println(WiFi.localIP());
  server.begin();
  stopMotors();
}

void loop() {
  WiFiClient client = server.available();
  if (client) {
    String request = "";
    while (client.connected() && client.available()) {
      char c = client.read();
      request += c;
      if (c == '\n') break;
    }

    if (request.indexOf("THR?value=") >= 0) {
      int start = request.indexOf("THR?value=") + 10;
      int end = request.indexOf(' ', start);
      if (end < 0) end = request.length();
      int raw = constrain(request.substring(start, end).toInt(), -255, 255);
      throttle = (INVERT_THROTTLE ? -raw : raw);
      updateMotors();
      client.println("HTTP/1.1 200 OK");
      client.println("Content-Type: text/plain");
      client.println();
      client.println("OK");
    }
    else if (request.indexOf("STR?value=") >= 0) {
      int start = request.indexOf("STR?value=") + 10;
      int end = request.indexOf(' ', start);
      if (end < 0) end = request.length();
      int raw = constrain(request.substring(start, end).toInt(), -255, 255);
      steering = (INVERT_STEERING ? -raw : raw);
      updateMotors();
      client.println("HTTP/1.1 200 OK");
      client.println("Content-Type: text/plain");
      client.println();
      client.println("OK");
    }
    else if (request.indexOf("STOP") >= 0) {
      throttle = 0;
      steering = 0;
      updateMotors();
      client.println("HTTP/1.1 200 OK");
      client.println("Content-Type: text/plain");
      client.println();
      client.println("OK");
    }
    else if (request.indexOf("SPIN") >= 0) {
      throttle = 120;
      steering = 255;
      updateMotors();
      client.println("HTTP/1.1 200 OK");
      client.println("Content-Type: text/plain");
      client.println();
      client.println("OK");
    }
    else {
      client.println("HTTP/1.1 200 OK");
      client.println("Content-Type: text/html");
      client.println();
      client.println("<html><body><h1>RC Car</h1></body></html>");
    }
    delay(10);
    client.stop();
  }
}

// ----- Car‑like steering, no pivot when throttle=0 -----
void updateMotors() {
  int left, right;

  if (throttle == 0) {
    left = 0;
    right = 0;
  }
  else if (throttle > 0) {
    left = throttle * (255 + steering) / 255;
    right = throttle * (255 - steering) / 255;
  }
  else {
    int absThrottle = -throttle;
    left = -absThrottle * (255 + steering) / 255;
    right = -absThrottle * (255 - steering) / 255;
  }

  left = constrain(left, -255, 255);
  right = constrain(right, -255, 255);

  digitalWrite(ENA, HIGH);
  digitalWrite(ENB, HIGH);
  setMotor(left, IN1, IN2, ENA);
  setMotor(right, IN3, IN4, ENB);

  Serial.print("T:");
  Serial.print(throttle);
  Serial.print(" S:");
  Serial.print(steering);
  Serial.print(" L:");
  Serial.print(left);
  Serial.print(" R:");
  Serial.println(right);
}

void setMotor(int pwm, int in1, int in2, int en) {
  if (pwm > 0) {
    digitalWrite(in1, HIGH); digitalWrite(in2, LOW);
    analogWrite(en, pwm);
  } else if (pwm < 0) {
    digitalWrite(in1, LOW); digitalWrite(in2, HIGH);
    analogWrite(en, -pwm);
  } else {
    digitalWrite(in1, LOW); digitalWrite(in2, LOW);
    analogWrite(en, 0);
  }
}

void stopMotors() {
  throttle = 0;
  steering = 0;
  updateMotors();
}