/* 
  Line Follower Robot (LFR)
  PID Control with Integrated Transporter Controller
*/

#include <Arduino.h>
#include <ESP32Servo.h>
#include "BluetoothSerial.h"

BluetoothSerial BT;

/* ================= MOTOR ================= */
/*
  RMF / RMB : Motor kanan maju / mundur
  LMF / LMB : Motor kiri maju / mundur
  RMS / LMS : Pin PWM speed motor kanan & kiri
  Pastikan wiring sesuai, karena arah motor ditentukan di setMotor()
*/
#define RMF 17
#define RMB 16
#define LMF 18
#define LMB 5
#define RMS 4
#define LMS 19

/* ================= SENSOR ================= */
/*
  SENSOR_COUNT = jumlah sensor garis
  sensorPins disusun dari KIRI → KANAN
  Urutan ini sangat penting karena dipakai untuk perhitungan posisi garis
*/
#define SENSOR_COUNT 10
const int sensorPins[SENSOR_COUNT] = { 39, 34, 35, 32, 33, 25, 26, 27, 14, 13 };

int sensor[SENSOR_COUNT];

/*
  threshold = batas ADC untuk menentukan hitam / putih
  Jika sensor terlalu sensitif atau lambat membaca garis,
  nilai ini WAJIB dituning sesuai kondisi lintasan
*/
int threshold[SENSOR_COUNT] = { 110, 110, 110, 110, 110, 110, 110, 110, 110, 110 };

/* ================= SPEED ================= */
/*
  maxSpeed        : batas maksimum PWM motor
  baseLeftSpeed   : kecepatan dasar motor kiri
  baseRightSpeed  : kecepatan dasar motor kanan
  turnSpeed       : kecepatan saat kehilangan garis (LF_LOST)
  Perbedaan baseLeft & baseRight digunakan untuk kompensasi motor tidak simetris
*/
int maxSpeed = 135;
int baseLeftSpeed = 100;
int baseRightSpeed = 95;
int turnSpeed = 90;

/* ================= PID ================= */
/*
  kp : pengaruh seberapa kuat robot mengoreksi arah
  ki : koreksi error jangka panjang (DISENGAJA 0 agar tidak osilasi)
  kd : peredam perubahan mendadak (bisa ditambah jika zig-zag)
*/
float kp = 85, ki = 0, kd = 0;

float error = 0, prevError = 0;
float integral = 0, integralLimit = 50;
float pidOutput = 0;

/*
  centerPoint = posisi ideal garis di tengah sensor
  Karena sensor 0–9, maka tengah = 4.5 (sensor 4 & 5)
*/
float centerPoint = 4.5;

/* ================= LINE ================= */
/*
  sensorSum   : jumlah sensor yang aktif (mendeteksi garis)
  linePosition: posisi rata-rata garis (weighted average)
  turnFlag    : mengingat arah belokan terakhir saat garis hilang
*/
int sensorSum = 0;
float linePosition = 0;
int turnFlag = 0;

/* ================= STOP DEBOUNCE ================= */
/*
  stopCounter  : counter untuk memastikan garis STOP benar-benar valid
  STOP_CONFIRM : jumlah loop berturut-turut sebelum benar-benar berhenti
*/
int stopCounter = 0;
#define STOP_CONFIRM 6

/* ================= LINE FSM ================= */
/*
  Finite State Machine Line Follower:
  LF_INIT       : reset semua variabel
  LF_WAIT_LINE  : menunggu garis muncul
  LF_FOLLOW     : mengikuti garis dengan PID
  LF_LOST       : garis hilang → cari berdasarkan memori belokan
  LF_STOP       : semua sensor aktif → garis STOP
*/
enum LFState {
  LF_INIT,
  LF_WAIT_LINE,
  LF_FOLLOW,
  LF_LOST,
  LF_STOP
};
LFState lfState = LF_INIT;

/* ================= SERVO ================= */
/*
  Servo hanya aktif di mode Transporter
  Tidak berpengaruh ke Line Follower
*/
Servo servoElbow, servoGripper;
#define SERVO_ELBOW_PIN 22
#define SERVO_GRIPPER_PIN 23

int elbowUp = 0, elbowDown = 78;
int gripperOpen = 70, gripperClose = 10;

/* ================= MODE ================= */
/*
  currentMode:
  'T' = Transporter (manual via Bluetooth)
  'N' = Line Follower (otomatis)
*/
char currentMode = 'T';
char lastMode = 'T';
char command = 'S';
String dataBuffer;

/* ================= MOTOR CTRL (FIXED) ================= */
/*
  Fungsi inti kontrol motor:
  + nilai positif  → maju
  + nilai negatif  → mundur
  + nilai 0        → berhenti
  PWM dibatasi maxSpeed agar motor aman
*/
void setMotor(int left, int right) {

  // LEFT MOTOR
  if (left > 0) {
    digitalWrite(LMF, HIGH);
    digitalWrite(LMB, LOW);
  } else if (left < 0) {
    digitalWrite(LMF, LOW);
    digitalWrite(LMB, HIGH);
  } else {
    digitalWrite(LMF, LOW);
    digitalWrite(LMB, LOW);
  }

  // RIGHT MOTOR
  if (right > 0) {
    digitalWrite(RMF, HIGH);
    digitalWrite(RMB, LOW);
  } else if (right < 0) {
    digitalWrite(RMF, LOW);
    digitalWrite(RMB, HIGH);
  } else {
    digitalWrite(RMF, LOW);
    digitalWrite(RMB, LOW);
  }

  analogWrite(LMS, constrain(abs(left), 0, maxSpeed));
  analogWrite(RMS, constrain(abs(right), 0, maxSpeed));
}

void stopMotor() {
  setMotor(0, 0);
}

/* ================= BLUETOOTH ================= */
/*
  Parsing data Bluetooth:
  - "T" / "N" → ganti mode
  - Karakter tunggal → perintah manual transporter
*/
void readBluetoothData() {
  while (BT.available()) {
    char c = BT.read();
    if (c == '\n') {
      if (dataBuffer == "T" || dataBuffer == "N") {
        currentMode = dataBuffer.charAt(0);
        stopMotor();
      } else if (currentMode == 'T' && dataBuffer.length() == 1) {
        command = dataBuffer.charAt(0);
      }
      dataBuffer = "";
    } else {
      dataBuffer += c;
    }
  }
}

/* ================= TRANSPORTER ================= */
/*
  Mode manual:
  Robot dikontrol penuh dari Bluetooth
*/
void TransporterMode() {
  switch (command) {
    case 'F': setMotor(255, 235); break;
    case 'B': setMotor(-255, -235); break;
    case 'L': setMotor(-255, 235); break;
    case 'R': setMotor(255, -235); break;
    case 'U': servoElbow.write(elbowUp); break;
    case 'D': servoElbow.write(elbowDown); break;
    case 'O': servoGripper.write(gripperOpen); break;
    case 'C': servoGripper.write(gripperClose); break;
    default: stopMotor(); break;
  }
}

/* ================= SENSOR READ ================= */
/*
  Membaca sensor → dikonversi menjadi digital (0/1)
  Menghitung posisi garis menggunakan weighted average
*/
void readSensor() {
  sensorSum = 0;
  int weightedSum = 0;

  for (int i = 0; i < SENSOR_COUNT; i++) {
    int raw = analogRead(sensorPins[i]);
    sensor[i] = (raw > threshold[i]) ? 1 : 0;
    sensorSum += sensor[i];
    weightedSum += sensor[i] * i;
  }

  // Jika garis hilang, posisi dikunci di tengah
  linePosition = (sensorSum > 0) ? (float)weightedSum / sensorSum : centerPoint;
}

/* ================= LINE FOLLOWER ================= */
/*
  Inti algoritma Line Follower:
  FSM + PID + memori arah belokan
*/
void LineFollowerMode() {

  readSensor();

  // Turn memory: menyimpan arah belokan terakhir
  if (sensor[8] == 1 && sensor[1] == 0) turnFlag = 1;  // belok kanan
  if (sensor[8] == 0 && sensor[1] == 1) turnFlag = 2;  // belok kiri

  switch (lfState) {

    case LF_INIT:
      stopMotor();
      prevError = integral = 0;
      turnFlag = 0;
      stopCounter = 0;
      lfState = LF_WAIT_LINE;
      break;

    case LF_WAIT_LINE:
      stopMotor();
      if (sensorSum > 0) lfState = LF_FOLLOW;
      break;

    case LF_FOLLOW:

      // Jika semua sensor mati → garis hilang
      if (sensorSum == 0) {
        lfState = LF_LOST;
        break;
      }

      // Jika hampir semua sensor aktif → STOP line
      if (sensorSum >= SENSOR_COUNT - 1) {
        lfState = LF_STOP;
        stopCounter = 0;
        break;
      }

      // PID calculation
      error = centerPoint - linePosition;
      integral = constrain(integral + error, -integralLimit, integralLimit);
      pidOutput = kp * error + kd * (error - prevError);
      prevError = error;

      setMotor(baseLeftSpeed + pidOutput,
               baseRightSpeed - pidOutput);
      break;

    case LF_LOST:
      // Cari garis berdasarkan arah belokan terakhir
      if (turnFlag == 1)
        setMotor(-turnSpeed, turnSpeed);
      else
        setMotor(turnSpeed, -turnSpeed);

      // Jika sensor tengah mendeteksi garis → lanjut follow
      if (sensor[4] == 1 || sensor[5] == 1) {
        turnFlag = 0;
        lfState = LF_FOLLOW;
      }
      break;

    case LF_STOP:
      stopMotor();

      // Debounce agar tidak false stop
      if (sensorSum >= SENSOR_COUNT - 1) {
        stopCounter++;
        if (stopCounter >= STOP_CONFIRM) {
          stopMotor();
        }
      } else {
        stopCounter = 0;
        lfState = LF_FOLLOW;
      }
      break;
  }
}

/* ================= SETUP ================= */
void setup() {
  Serial.begin(115200);
  BT.begin("TIM WORLD");

  pinMode(LMF, OUTPUT);
  pinMode(LMB, OUTPUT);
  pinMode(RMF, OUTPUT);
  pinMode(RMB, OUTPUT);
  pinMode(LMS, OUTPUT);
  pinMode(RMS, OUTPUT);

  servoElbow.attach(SERVO_ELBOW_PIN);
  servoGripper.attach(SERVO_GRIPPER_PIN);
  servoElbow.write(elbowUp);
  servoGripper.write(gripperOpen);

  // ADC ESP32 resolusi tinggi untuk sensor
  analogReadResolution(12);
  for (int i = 0; i < SENSOR_COUNT; i++)
    analogSetPinAttenuation(sensorPins[i], ADC_11db);

  stopMotor();
}

/* ================= LOOP ================= */
void loop() {

  readBluetoothData();

  // Reset FSM jika mode berubah
  if (currentMode != lastMode) {
    if (currentMode == 'N') lfState = LF_INIT;
    lastMode = currentMode;
  }

  if (currentMode == 'T') TransporterMode();
  else if (currentMode == 'N') LineFollowerMode();
}
