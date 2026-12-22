#include <Servo.h>

// Deklarasi objek servo untuk 4 derajat kebebasan (4-DoF)
Servo servoBase;
Servo servoShoulder;
Servo servoElbow;
Servo servoGripper;

// Pemetaan pin PWM Servo (Arduino Uno R3)
const int pinBase     = 9;   // Joint 1 (Base - theta1)
const int pinShoulder = 10;  // Joint 2 (Shoulder - theta2)
const int pinElbow    = 11;  // Joint 3 (Elbow - theta3)
const int pinGripper  = 6;   // Joint 4 (Gripper - theta4)

// Pemetaan pin Kendali Interaktif (Opsi B: Touch Sensor & Limit Switch)
const int pinTombolAuto = 2; // Touch Sensor 1: Pemicu Otomatis Pick-and-Place
const int pinLimit      = 3; // Touch Sensor 3: Limit Switch Pengaman (STOP)
const int pinTombolStep = 4; // Touch Sensor 2: Kendali Incremental Bertahap

// Batas sudut aman (Workspace Safety Limits) agar bebas benturan rangka 3D
const int MIN_LIM[4] = {10, 35, 30, 25};
const int MAX_LIM[4] = {170, 145, 150, 145};

// Posisi sudut aktual & target tiap sendi: {Base, Shoulder, Elbow, Gripper}
// Home Position sesuai modul Bab 10: (90, 90, 90, 40)
int pos[4]    = {90, 90, 90, 40};
int target[4] = {90, 90, 90, 40};

// State-machine non-blocking (aman 100% dari watchdog 10 detik Constructa)
bool modeAuto = false;
int tahapAuto = 0;
int jedaTahap = 0;

// Status Limit Switch & tombol
bool limitAktif  = false;
bool prevAutoBtn = false;
bool prevStepBtn = false;
int indeksStep   = 0;

// Buffer Serial non-blocking (tanpa String / readStringUntil)
char bufSerial[40];
int idxSerial = 0;

void tulisServo(int id, int sudut) {
  if (id == 0) servoBase.write(sudut);
  else if (id == 1) servoShoulder.write(sudut);
  else if (id == 2) servoElbow.write(sudut);
  else if (id == 3) servoGripper.write(sudut);
}

void setTargetAman(int id, int sudut) {
  target[id] = constrain(sudut, MIN_LIM[id], MAX_LIM[id]);
}

bool semuaSampai() {
  for (int i = 0; i < 4; i++) {
    if (pos[i] != target[i]) return false;
  }
  return true;
}

// Menggerakkan servo 1 derajat per siklus loop() (interpolasi gerakHalus non-blocking)
void updateGerakHalus() {
  for (int i = 0; i < 4; i++) {
    if (pos[i] < target[i]) {
      pos[i] = pos[i] + 2;
      if (pos[i] > target[i]) pos[i] = target[i];
      tulisServo(i, pos[i]);
    } else if (pos[i] > target[i]) {
      pos[i] = pos[i] - 2;
      if (pos[i] < target[i]) pos[i] = target[i];
      tulisServo(i, pos[i]);
    }
  }
}

void prosesTahapAuto() {
  if (semuaSampai()) {
    if (jedaTahap > 0) {
      jedaTahap--;
    } else if (tahapAuto == 0) {
      Serial.println("[AUTO 1/8] Putar Base ke titik ambil (60 deg)");
      setTargetAman(0, 60);
      jedaTahap = 12;
      tahapAuto = 1;
    } else if (tahapAuto == 1) {
      Serial.println("[AUTO 2/8] Turunkan Shoulder (106) & Elbow (76)");
      setTargetAman(1, 106);
      setTargetAman(2, 76);
      jedaTahap = 12;
      tahapAuto = 2;
    } else if (tahapAuto == 2) {
      Serial.println("[AUTO 3/8] Tutup Gripper (130) - Objek terjepit");
      setTargetAman(3, 130);
      jedaTahap = 18;
      tahapAuto = 3;
    } else if (tahapAuto == 3) {
      Serial.println("[AUTO 4/8] Angkat lengan (Shoulder 86, Elbow 94)");
      setTargetAman(1, 86);
      setTargetAman(2, 94);
      jedaTahap = 12;
      tahapAuto = 4;
    } else if (tahapAuto == 4) {
      Serial.println("[AUTO 5/8] Putar Base ke titik letak (120 deg)");
      setTargetAman(0, 120);
      jedaTahap = 12;
      tahapAuto = 5;
    } else if (tahapAuto == 5) {
      Serial.println("[AUTO 6/8] Turunkan lengan ke zona letak");
      setTargetAman(1, 104);
      setTargetAman(2, 78);
      jedaTahap = 12;
      tahapAuto = 6;
    } else if (tahapAuto == 6) {
      Serial.println("[AUTO 7/8] Buka Gripper (40) - Objek dilepaskan");
      setTargetAman(3, 40);
      jedaTahap = 18;
      tahapAuto = 7;
    } else if (tahapAuto == 7) {
      Serial.println("[AUTO 8/8] Kembali ke Home Position (90, 90, 90, 40)");
      setTargetAman(0, 90);
      setTargetAman(1, 90);
      setTargetAman(2, 90);
      setTargetAman(3, 40);
      jedaTahap = 10;
      tahapAuto = 8;
    } else {
      Serial.println("[AUTO] Selesai - Kembali ke Home Position.");
      modeAuto = false;
      tahapAuto = 0;
    }
  }
}

void jalankanIncremental() {
  indeksStep = (indeksStep + 1) % 5;
  if (indeksStep == 1) {
    Serial.println("[STEP 1] Putar Base +20 deg & Buka Gripper");
    setTargetAman(0, pos[0] + 20);
    setTargetAman(3, 40);
  } else if (indeksStep == 2) {
    Serial.println("[STEP 2] Turunkan Shoulder (105) & Tekuk Elbow (78)");
    setTargetAman(1, 105);
    setTargetAman(2, 78);
  } else if (indeksStep == 3) {
    Serial.println("[STEP 3] Tutup Gripper (125 deg)");
    setTargetAman(3, 125);
  } else if (indeksStep == 4) {
    Serial.println("[STEP 4] Putar Base ke kiri (60) & Angkat Shoulder (85)");
    setTargetAman(0, 60);
    setTargetAman(1, 85);
  } else {
    Serial.println("[STEP 5] Kembali ke Home Position (90, 90, 90, 40)");
    setTargetAman(0, 90);
    setTargetAman(1, 90);
    setTargetAman(2, 90);
    setTargetAman(3, 40);
  }
}

void eksekusiPerintahSerial(char *cmd) {
  // Cek perintah AUTO
  if ((cmd[0] == 'A' || cmd[0] == 'a') && (cmd[1] == 'U' || cmd[1] == 'u')) {
    if (!limitAktif) {
      Serial.println("[AUTO] Memulai sekuens Pick and Place...");
      modeAuto = true;
      tahapAuto = 0;
      jedaTahap = 0;
    }
    return;
  }
  // Cek perintah HOME
  if ((cmd[0] == 'H' || cmd[0] == 'h') && (cmd[1] == 'O' || cmd[1] == 'o')) {
    modeAuto = false;
    tahapAuto = 0;
    Serial.println("[MANUAL] Kembali ke Home Position (90, 90, 90, 40)");
    setTargetAman(0, 90);
    setTargetAman(1, 90);
    setTargetAman(2, 90);
    setTargetAman(3, 40);
    return;
  }
  // Cek perintah RESET
  if ((cmd[0] == 'R' || cmd[0] == 'r') && (cmd[1] == 'E' || cmd[1] == 'e')) {
    limitAktif = false;
    modeAuto = false;
    tahapAuto = 0;
    Serial.println("[INFO] Status sistem direset.");
    return;
  }
  // Parsing 4 sudut manual: Base,Shoulder,Elbow,Gripper (cth: 60,115,75,120)
  int vals[4] = {0, 0, 0, 0};
  int vIdx = 0;
  bool adaAngka = false;
  for (int i = 0; cmd[i] != '\0' && vIdx < 4; i++) {
    if (cmd[i] >= '0' && cmd[i] <= '9') {
      vals[vIdx] = vals[vIdx] * 10 + (cmd[i] - '0');
      adaAngka = true;
    } else if (cmd[i] == ',') {
      vIdx++;
    }
  }
  if (vIdx == 3 && adaAngka && !limitAktif) {
    modeAuto = false;
    for (int i = 0; i < 4; i++) setTargetAman(i, vals[i]);
    Serial.print("[MANUAL] Bergerak ke -> Base: "); Serial.print(target[0]);
    Serial.print(" | Shoulder: "); Serial.print(target[1]);
    Serial.print(" | Elbow: "); Serial.print(target[2]);
    Serial.print(" | Gripper: "); Serial.println(target[3]);
  }
}

void setup() {
  Serial.begin(9600);

  pinMode(pinTombolAuto, INPUT);
  pinMode(pinLimit, INPUT);
  pinMode(pinTombolStep, INPUT);

  servoBase.attach(pinBase);
  servoShoulder.attach(pinShoulder);
  servoElbow.attach(pinElbow);
  servoGripper.attach(pinGripper);

  for (int i = 0; i < 4; i++) tulisServo(i, pos[i]);

  Serial.println("=== SISTEM KENDALI ROBOT ARM 4-DOF BAB 10 SIAP ===");
  Serial.println("Home Position: 90, 90, 90, 40");
  Serial.println("Ketik 'AUTO', 'HOME', atau 4 sudut (cth: 60,115,75,120)");
  Serial.println("Tombol: D2=Auto | D4=Incremental | D3=Limit Switch STOP");
}

void loop() {
  // 1. Cek Limit Switch (Pin D3) secara instan setiap 15 ms
  if (digitalRead(pinLimit) == HIGH) {
    if (!limitAktif) {
      limitAktif = true;
      modeAuto = false;
      tahapAuto = 0;
      for (int i = 0; i < 4; i++) target[i] = pos[i];
      Serial.println("[PERINGATAN] Limit Switch (D3) TERTEKAN! Semua servo DIHENTIKAN.");
    }
    delay(40);
    return;
  } else if (limitAktif) {
    limitAktif = false;
    Serial.println("[INFO] Limit Switch (D3) dilepas. Sistem kembali siap.");
  }

  // 2. Cek Touch Sensor 1 (Pin D2) -> Pemicu Otomatis Pick-and-Place
  bool autoNow = (digitalRead(pinTombolAuto) == HIGH);
  if (autoNow && !prevAutoBtn && !modeAuto) {
    Serial.println("[AUTO] Memulai sekuens Pick and Place (via Touch D2)...");
    modeAuto = true;
    tahapAuto = 0;
    jedaTahap = 0;
  }
  prevAutoBtn = autoNow;

  // 3. Cek Touch Sensor 2 (Pin D4) -> Gerak Incremental Bertahap
  bool stepNow = (digitalRead(pinTombolStep) == HIGH);
  if (stepNow && !prevStepBtn && !modeAuto) {
    jalankanIncremental();
  }
  prevStepBtn = stepNow;

  // 4. Baca Serial Monitor secara non-blocking (1 karakter per cek)
  if (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (idxSerial > 0) {
        bufSerial[idxSerial] = '\0';
        eksekusiPerintahSerial(bufSerial);
        idxSerial = 0;
      }
    } else if (idxSerial < 38) {
      bufSerial[idxSerial++] = c;
    }
  }

  // 5. Jalankan 1 langkah halus (non-blocking) & state-machine Auto
  if (modeAuto) prosesTahapAuto();
  updateGerakHalus();

  delay(30);
}