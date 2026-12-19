// Closed-loop lock-on for HC-SR04 + SG90 on Arduino Uno (Algorithm 1 of the paper).
// NOT yet tested on hardware. Distances are sent in millimetres, angles in degrees.
#include <Servo.h>

const uint8_t TRIG = 9, ECHO = 10, SERVO_PIN = 6, LED = 13;
const float STEP = 5.0, DELTA = 3.0;
const float D_LOCK = 0.8, MARGIN = 0.2;           // metres
const float KP = 2.0, KI = 0.05, KD = 0.8;

Servo servo;
bool lockOn = false;
float thetaTrack = 0.0, integ = 0.0, ePrev = 0.0;

// Round-trip time in microseconds -> metres: t * 3.43e-4 / 2  (speed of sound about 343 m/s)
float measureDistance() {
  digitalWrite(TRIG, LOW);  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  unsigned long t = pulseIn(ECHO, HIGH, 25000UL);   // 25 ms timeout is about 4.3 m
  if (t == 0) return 4.0;                           // no echo: treat as maximum range
  return t * 3.43e-4f / 2.0f;
}

float measureAt(float angle) {
  angle = constrain(angle, 0.0, 180.0);
  servo.write((int)(angle + 0.5));
  delay(25);                                        // short settle for small probe moves
  return measureDistance();
}

void emit(float theta, float d, int lk) {
  Serial.print(F("{\"theta\":")); Serial.print(theta, 1);
  Serial.print(F(",\"d\":"));     Serial.print(d, 3);
  Serial.print(F(",\"t\":"));     Serial.print(millis());
  Serial.print(F(",\"lock\":"));  Serial.print(lk);
  Serial.println(F("}"));
}

void setup() {
  pinMode(TRIG, OUTPUT); pinMode(ECHO, INPUT); pinMode(LED, OUTPUT);
  servo.attach(SERVO_PIN);
  Serial.begin(115200);
}

void loop() {
  if (!lockOn) {
    for (float th = 0.0; th <= 180.0; th += STEP) {
      servo.write((int)(th + 0.5));
      delay(300);
      float d = measureDistance();
      emit(th, d, 0);
      if (d < D_LOCK) {
        thetaTrack = th; lockOn = true; integ = 0.0; ePrev = 0.0;
        digitalWrite(LED, HIGH);
        break;
      }
    }
  } else {
    float dc = measureAt(thetaTrack);
    float dp = measureAt(thetaTrack + DELTA);
    float dm = measureAt(thetaTrack - DELTA);
    float e;
    if (dp >= D_LOCK + MARGIN && dm >= D_LOCK + MARGIN) e = 0.0;
    else e = (dp < dm) ? DELTA : -DELTA;
    integ += e;
    float u = KP * e + KI * integ + KD * (e - ePrev);
    ePrev = e;
    thetaTrack = constrain(thetaTrack + u, 0.0, 180.0);
    servo.write((int)(thetaTrack + 0.5));
    delay(100);
    emit(thetaTrack, dc, 1);
    if (dc >= D_LOCK + MARGIN) { lockOn = false; integ = 0.0; digitalWrite(LED, LOW); }
  }
}
