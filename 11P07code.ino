#include <Servo.h>

// Arduino pin assignment
#define PIN_LED   9   // LED active-low
#define PIN_TRIG  12  // sonar sensor TRIGGER
#define PIN_ECHO  13  // sonar sensor ECHO
#define PIN_SERVO 10  // servo motor

// sonar parameters
#define SND_VEL 346.0     // sound velocity at 24°C (m/s)
#define INTERVAL 25       // sampling interval (ms)
#define PULSE_DURATION 10 // trigger pulse (μs)
#define _DIST_MIN 180.0   // minimum distance (mm)
#define _DIST_MAX 360.0   // maximum distance (mm)

#define TIMEOUT 20000UL                  // 20ms timeout (μs)
#define SCALE (0.001 * 0.5 * SND_VEL)    // convert μs to mm

#define _EMA_ALPHA 0.3   // EMA weight (0~1)

// servo PWM duty
#define _DUTY_MIN 1000   // 0 degree
#define _DUTY_NEU 1500   // 90 degree
#define _DUTY_MAX 2000   // 180 degree

// global variables
float dist_ema = _DIST_MIN;
float dist_prev = _DIST_MIN;
unsigned long last_sampling_time = 0;

Servo myservo;

void setup() {
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  digitalWrite(PIN_TRIG, LOW);

  myservo.attach(PIN_SERVO);
  myservo.writeMicroseconds(_DUTY_NEU);

  Serial.begin(57600);
}

void loop() {
  // maintain fixed sampling rate
  if (millis() - last_sampling_time < INTERVAL) return;
  last_sampling_time = millis();

  float dist_raw = USS_measure(PIN_TRIG, PIN_ECHO);
  float dist_filtered;

  // range filter
  if ((dist_raw <= 0.0) || (dist_raw < _DIST_MIN) || (dist_raw > _DIST_MAX)) {
    dist_filtered = dist_prev;
    digitalWrite(PIN_LED, HIGH);   // OFF
  } else {
    dist_filtered = dist_raw;
    dist_prev = dist_raw;
    digitalWrite(PIN_LED, LOW);    // ON
  }

  // EMA filter
  dist_ema = _EMA_ALPHA * dist_filtered + (1.0 - _EMA_ALPHA) * dist_ema;

  // distance → servo angle
   // ✅ distance → servo angle (수정 버전)
    // ✅ distance → servo angle
  float angle;
  if (dist_ema <= _DIST_MIN) angle = 0;
  else if (dist_ema >= 350.0) angle = 180;
  else angle = (dist_ema - 180.0) * 180.0 / (170.0);  // 18~35cm → 0~180°

  // ✅ 비선형 보정
  float correctedAngle = angle;
  if (angle < 30)
    correctedAngle = angle * 0.7;                // 저각 민감도 낮춤
  else if (angle > 150)
    correctedAngle = 150 + (angle - 150) * 1.3;  // 고각 민감도 증가

  // ✅ 각도 제한
  if (correctedAngle < 0) correctedAngle = 0;
  if (correctedAngle > 180) correctedAngle = 180;

  // ✅ PWM 보정 범위
  int duty = map((int)correctedAngle, 0, 180, 1100, 1900);
  myservo.writeMicroseconds(duty);



  // Serial output for plotter
  Serial.print("Min:");    Serial.print(_DIST_MIN);
  Serial.print(",dist:");  Serial.print(dist_raw);
  Serial.print(",ema:");   Serial.print(dist_ema);
  Serial.print(",Servo:"); Serial.print(angle);
  Serial.print(",Max:");   Serial.print(_DIST_MAX);
  Serial.println();
}

// safe ultrasonic measure (mm)
float USS_measure(int TRIG, int ECHO) {
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(PULSE_DURATION);
  digitalWrite(TRIG, LOW);

  unsigned long duration = pulseIn(ECHO, HIGH, TIMEOUT);
  if (duration == 0) return 0.0;  // no echo received
  return duration * SCALE;        // convert to mm
}
