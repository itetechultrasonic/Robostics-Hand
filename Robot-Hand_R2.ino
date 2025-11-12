/************************************************************
 * Bàn tay robot ASL (5 ngón + cổ tay) dùng Arduino Nano
 * HC-05: D7 (TX từ Nano) / D8 (RX vào Nano) qua SoftwareSerial
 * Gửi CHỮ HOA qua Serial/BT; 1 ký tự sẽ chạy sau ~120 ms nếu không có '\n'
 *
 * Hiệu chuẩn:
 *  Thumb:  OPEN 40°   CLOSE 150°
 *  Index:  OPEN 45°   CLOSE 160°
 *  Middle: OPEN 40°   CLOSE 170°
 *  Ring:   OPEN 50°   CLOSE 180°
 *  Pinky:  OPEN 20°   CLOSE 170°
 *  Wrist:  CENTER 15° (RIGHT ~40°, LEFT ~20°)
 *
 * Thứ tự chuyển động:
 *  - Tới pose:  Index → Middle → Ring → Pinky → Thumb → Wrist
 *  - Về Home:   Wrist → Thumb → Pinky → Ring → Middle → Index
 ************************************************************/

#include <Servo.h>
#include <SoftwareSerial.h>

// ====== CẤU HÌNH ======
#define USE_BT           0   // 1 = Bật Bluetooth, 0 = Tắt để test USB
#define DEBUG_IO         1   // 1 = In từng byte nguồn vào
#define BT_BAUD          9600  // đổi 38400 nếu firmware bạn đặt như vậy

// ĐẢO CHIỀU SERVO (0 = thường, 1 = đảo)
#define THUMB_INV  0
#define INDEX_INV  0
#define MIDDLE_INV 0
#define RING_INV   0
#define PINKY_INV  0
#define WRIST_INV  0

// -------------------- Chân servo --------------------
const uint8_t PIN_SERVO_THUMB  = 11;
const uint8_t PIN_SERVO_INDEX  = 10;
const uint8_t PIN_SERVO_MIDDLE = 9;
const uint8_t PIN_SERVO_RING   = 6;
const uint8_t PIN_SERVO_PINKY  = 5;
const uint8_t PIN_SERVO_WRIST  = 3;   // GIỮ nguyên như bạn gửi

// HC-05: D7 (TX từ Nano) / D8 (RX vào Nano)
const uint8_t PIN_BT_TX = 7;  // TX Nano -> RX HC-05 (qua chia áp 2k:1k)
const uint8_t PIN_BT_RX = 8;  // RX Nano <- TX HC-05 (trực tiếp)
SoftwareSerial BT(PIN_BT_RX, PIN_BT_TX); // (RX, TX)

// -------------------- Servo object --------------------
Servo sThumb, sIndex, sMiddle, sRing, sPinky, sWrist;

// -------------------- Hiệu chuẩn --------------------
const int THUMB_OPEN   = 40;
const int THUMB_CLOSE  = 150;

const int INDEX_OPEN   = 45;
const int INDEX_CLOSE  = 160;

const int MIDDLE_OPEN  = 40;
const int MIDDLE_CLOSE = 170;

const int RING_OPEN    = 50;
const int RING_CLOSE   = 180;

const int PINKY_OPEN   = 20;
const int PINKY_CLOSE  = 170;

// Cổ tay
const int WRIST_CENTER = 15;
const int WRIST_RIGHT  = 40;
const int WRIST_LEFT   = 20;
const int WRIST_SWEEP1 = 30;  // cho 'J'
const int WRIST_SWEEP2 = 40;  // cho 'Z'

// -------------------- Hồ sơ chuyển động --------------------
const int SLEW_STEP_DEG         = 1;
const int SLEW_STEP_DELAY       = 10;   // ms
const int INTER_CHAR_MS         = 180;  // nghỉ giữa ký tự
const int INTER_POSE_MS         = 120;
const int SETTLE_EACH_JOINT_MS  = 10;

// -------------------- Cấu trúc tư thế --------------------
struct Pose {
  uint8_t T; // Thumb
  uint8_t I; // Index
  uint8_t M; // Middle
  uint8_t R; // Ring
  uint8_t P; // Pinky
  uint8_t W; // Wrist
};

// Giới hạn 0..180°
int clamp180(int x){ return (x<0)?0:((x>180)?180:x); }
// Mapping đảo chiều logic->vật lý
inline int physT(int a){ return THUMB_INV  ? (180 - a) : a; }
inline int physI(int a){ return INDEX_INV  ? (180 - a) : a; }
inline int physM(int a){ return MIDDLE_INV ? (180 - a) : a; }
inline int physR(int a){ return RING_INV   ? (180 - a) : a; }
inline int physP(int a){ return PINKY_INV  ? (180 - a) : a; }
inline int physW(int a){ return WRIST_INV  ? (180 - a) : a; }

// -------------------- Tư thế cơ bản --------------------
Pose POSE_OPEN_HAND = {
  (uint8_t)THUMB_OPEN, (uint8_t)INDEX_OPEN, (uint8_t)MIDDLE_OPEN,
  (uint8_t)RING_OPEN,  (uint8_t)PINKY_OPEN, (uint8_t)WRIST_CENTER
};

Pose POSE_FIST = {
  (uint8_t)THUMB_CLOSE, (uint8_t)INDEX_CLOSE, (uint8_t)MIDDLE_CLOSE,
  (uint8_t)RING_CLOSE,  (uint8_t)PINKY_CLOSE, (uint8_t)WRIST_CENTER
};

// -------------------- Ánh xạ ASL (xấp xỉ) --------------------
Pose POSE_A = {THUMB_CLOSE, INDEX_CLOSE, MIDDLE_CLOSE, RING_CLOSE, PINKY_CLOSE, WRIST_CENTER};
Pose POSE_B = {THUMB_CLOSE, INDEX_OPEN,  MIDDLE_OPEN,  RING_OPEN,  PINKY_OPEN,  WRIST_CENTER};
Pose POSE_C = {60, 70, 70, 80, 50, WRIST_CENTER};
Pose POSE_D = {THUMB_CLOSE, INDEX_OPEN,  MIDDLE_CLOSE, RING_CLOSE, PINKY_CLOSE, WRIST_CENTER};
Pose POSE_E = {120,100,120,130,100,WRIST_CENTER};
Pose POSE_F = {40,50,45,50,50,WRIST_CENTER};
Pose POSE_G = {THUMB_OPEN, INDEX_OPEN, 160,170,170,WRIST_RIGHT};
Pose POSE_H = {THUMB_CLOSE, INDEX_OPEN, MIDDLE_OPEN, RING_CLOSE, PINKY_CLOSE, WRIST_RIGHT};
Pose POSE_I = {THUMB_CLOSE, INDEX_CLOSE, MIDDLE_CLOSE, RING_CLOSE, PINKY_OPEN, WRIST_CENTER};
Pose POSE_J_BASE = POSE_I;
Pose POSE_K = {THUMB_OPEN, INDEX_OPEN, MIDDLE_OPEN, RING_CLOSE, PINKY_CLOSE, WRIST_CENTER};
Pose POSE_L = {THUMB_OPEN, INDEX_OPEN, MIDDLE_CLOSE, RING_CLOSE, PINKY_CLOSE, WRIST_CENTER};
Pose POSE_M = {THUMB_CLOSE, INDEX_CLOSE, MIDDLE_CLOSE, 170, 50, WRIST_CENTER};
Pose POSE_N = {THUMB_CLOSE, 150, 160, 50, 20, WRIST_CENTER};
Pose POSE_O = {60,70,70,80,60,WRIST_CENTER};
Pose POSE_P = {THUMB_OPEN, INDEX_OPEN, MIDDLE_OPEN, RING_CLOSE, PINKY_CLOSE, WRIST_RIGHT};
Pose POSE_Q = {THUMB_OPEN, INDEX_OPEN, 170,180,170,WRIST_RIGHT};
Pose POSE_R = {THUMB_CLOSE, 60, 50, 170, 170, WRIST_CENTER};
Pose POSE_S = POSE_FIST;
Pose POSE_T = {120,100,100,170,170,WRIST_CENTER};
Pose POSE_U = {THUMB_CLOSE, INDEX_OPEN, MIDDLE_OPEN, RING_CLOSE, PINKY_CLOSE, WRIST_CENTER};
Pose POSE_V = {THUMB_CLOSE, INDEX_OPEN, MIDDLE_OPEN, RING_CLOSE, PINKY_CLOSE, WRIST_CENTER};
Pose POSE_W = {THUMB_CLOSE, INDEX_OPEN, MIDDLE_OPEN, RING_OPEN,  PINKY_CLOSE, WRIST_CENTER};
Pose POSE_X = {THUMB_CLOSE, 80, 170, 180, 170, WRIST_CENTER};
Pose POSE_Y = {THUMB_OPEN, INDEX_CLOSE, MIDDLE_CLOSE, RING_CLOSE, PINKY_OPEN,  WRIST_CENTER};
Pose POSE_Z_BASE = {THUMB_CLOSE, INDEX_OPEN, MIDDLE_CLOSE, RING_CLOSE, PINKY_CLOSE, WRIST_CENTER};

// Số 0–9
Pose POSE_0 = {60,70,70,80,60,WRIST_CENTER};
Pose POSE_1 = {THUMB_CLOSE, INDEX_OPEN,  MIDDLE_CLOSE, RING_CLOSE, PINKY_CLOSE, WRIST_CENTER};
Pose POSE_2 = {THUMB_CLOSE, INDEX_OPEN,  MIDDLE_OPEN,  RING_CLOSE, PINKY_CLOSE, WRIST_CENTER};
Pose POSE_3 = {THUMB_OPEN,  INDEX_OPEN,  MIDDLE_OPEN,  RING_CLOSE, PINKY_CLOSE, WRIST_CENTER};
Pose POSE_4 = {THUMB_CLOSE, INDEX_OPEN,  MIDDLE_OPEN,  RING_OPEN,  PINKY_OPEN,  WRIST_CENTER};
Pose POSE_5 = {THUMB_OPEN,  INDEX_OPEN,  MIDDLE_OPEN,  RING_OPEN,  PINKY_OPEN,  WRIST_CENTER};
Pose POSE_6 = {THUMB_OPEN,  INDEX_CLOSE, MIDDLE_CLOSE, RING_CLOSE, PINKY_OPEN,  WRIST_CENTER};
Pose POSE_7 = {THUMB_OPEN,  INDEX_OPEN,  MIDDLE_CLOSE, RING_CLOSE, PINKY_CLOSE, WRIST_CENTER};
Pose POSE_8 = {THUMB_OPEN,  INDEX_CLOSE, MIDDLE_OPEN,  RING_CLOSE, PINKY_CLOSE, WRIST_CENTER};
Pose POSE_9 = {THUMB_OPEN,  INDEX_OPEN,  MIDDLE_CLOSE, RING_CLOSE, PINKY_OPEN,  WRIST_CENTER};

// -------------------- Trạng thái chạy --------------------
int curT, curI, curM, curR, curP, curW;  // BỎ volatile để tham chiếu hợp lệ

// ====== Bộ đệm nhập liệu ======
static char   inbuf[128];
static size_t inlen = 0;
unsigned long lastCharMs = 0;
const unsigned long LINE_IDLE_TIMEOUT_MS = 120; // 1 ký tự chạy sớm

static char   readyBuf[128];
static size_t readyLen = 0;
bool          lineReady = false;
bool          busy      = false;

// Khai báo trước
void processBufferC(const char* buf, size_t len);

// -------------------- Servo helpers --------------------
void attachAll(){
  // Có thể mở rộng dải xung nếu cần: attach(pin, minUs, maxUs)
  sThumb.attach(PIN_SERVO_THUMB);
  sIndex.attach(PIN_SERVO_INDEX);
  sMiddle.attach(PIN_SERVO_MIDDLE);
  sRing.attach(PIN_SERVO_RING);
  sPinky.attach(PIN_SERVO_PINKY);
  sWrist.attach(PIN_SERVO_WRIST);
}

void writeAll(int T,int I,int M,int R,int P,int W){
  sThumb.write( physT(T) );
  sIndex.write( physI(I) );
  sMiddle.write( physM(M) );
  sRing .write( physR(R) );
  sPinky.write( physP(P) );
  sWrist.write( physW(W) );
}

// -------------------- I/O không nghẽn --------------------
void pumpInput(Stream &port){
  int budget = 64; // tránh chiếm CPU quá lâu
  while (budget-- > 0 && port.available()){
    char c = port.read();
    lastCharMs = millis();

    #if DEBUG_IO
      if (&port == &BT) Serial.print(F("[BT] "));
      else              Serial.print(F("[USB] "));
      Serial.write(c); Serial.println();
    #endif

    if (c == '\r' || c == '\n'){
      if (!busy && inlen > 0){
        size_t n = (inlen > sizeof(readyBuf)-1) ? sizeof(readyBuf)-1 : inlen;
        memcpy(readyBuf, inbuf, n);
        readyBuf[n] = '\0';
        readyLen  = n;
        lineReady = true;
        inlen = 0;
      } else {
        if (busy && !lineReady && inlen > 0){
          size_t n = (inlen > sizeof(readyBuf)-1) ? sizeof(readyBuf)-1 : inlen;
          memcpy(readyBuf, inbuf, n);
          readyBuf[n] = '\0';
          readyLen  = n;
          lineReady = true;
          inlen = 0;
        } else {
          if (inlen >= sizeof(inbuf)-2) inlen = 0;
        }
      }
      continue;
    }
if (c >= 'a' && c <= 'z') c = c - 'a' + 'A';

    if (inlen < sizeof(inbuf)-2){
      inbuf[inlen++] = c;
      inbuf[inlen]   = '\0';
    } else {
      inbuf[sizeof(inbuf)-2] = '\0';
    }
  }

  // Auto-commit 1 ký tự
  if (!busy && inlen > 0 && (millis() - lastCharMs) > LINE_IDLE_TIMEOUT_MS){
    size_t n = (inlen > sizeof(readyBuf)-1) ? sizeof(readyBuf)-1 : inlen;
    memcpy(readyBuf, inbuf, n);
    readyBuf[n] = '\0';
    readyLen  = n;
    lineReady = true;
    inlen = 0;
  }
}

inline void serviceIO(){
  pumpInput(Serial);
  #if USE_BT
    pumpInput(BT);
  #endif
}

// -------------------- Di chuyển từng khớp --------------------
void settleWait(unsigned long ms){
  unsigned long t0 = millis();
  while (millis() - t0 < ms) serviceIO();
}

void moveOne(int &curVar, int target){
  target = clamp180(target);
  while (curVar != target){
    curVar += (curVar < target ? SLEW_STEP_DEG : -SLEW_STEP_DEG);
    if (abs(curVar - target) < SLEW_STEP_DEG) curVar = target;
    writeAll(curT,curI,curM,curR,curP,curW);
    unsigned long t0 = millis();
    while (millis() - t0 < (unsigned long)SLEW_STEP_DELAY) serviceIO();
  }
  settleWait(SETTLE_EACH_JOINT_MS);
}

// -------------------- Thứ tự di chuyển --------------------
void slewToOrdered_Forward(const Pose& p){
  moveOne(curI, p.I);
  moveOne(curM, p.M);
  moveOne(curR, p.R);
  moveOne(curP, p.P);
  moveOne(curT, p.T);
  moveOne(curW, p.W); // cổ tay cuối
}

void slewToOrdered_Reverse(const Pose& p){
  moveOne(curW, p.W);
  moveOne(curT, p.T);
  moveOne(curP, p.P);
  moveOne(curR, p.R);
  moveOne(curM, p.M);
  moveOne(curI, p.I);
}

// -------------------- Quét cổ tay cho J/Z --------------------
void wristSweep(int fromDeg,int toDeg,int step=2,int dwell=10){
  fromDeg=clamp180(fromDeg); toDeg=clamp180(toDeg);
  if(fromDeg<toDeg){
    for(int w=fromDeg; w<=toDeg; w+=step){
      curW=w; sWrist.write( physW(curW) );
      unsigned long t0=millis(); while(millis()-t0<(unsigned long)dwell) serviceIO();
    }
  }else{
    for(int w=fromDeg; w>=toDeg; w-=step){
      curW=w; sWrist.write( physW(curW) );
      unsigned long t0=millis(); while(millis()-t0<(unsigned long)dwell) serviceIO();
    }
  }
}

// -------------------- Về mặc định --------------------
void goDefault(){
  slewToOrdered_Reverse(POSE_OPEN_HAND);
  settleWait(INTER_POSE_MS);
}

// -------------------- Ánh xạ ký tự & thi hành --------------------
bool poseForChar(char c, Pose &out){
  if (c>='A' && c<='Z'){
    switch(c){
      case 'A': out=POSE_A; return true; case 'B': out=POSE_B; return true; case 'C': out=POSE_C; return true;
      case 'D': out=POSE_D; return true; case 'E': out=POSE_E; return true; case 'F': out=POSE_F; return true;
      case 'G': out=POSE_G; return true; case 'H': out=POSE_H; return true; case 'I': out=POSE_I; return true;
      case 'J': out=POSE_J_BASE; return true; case 'K': out=POSE_K; return true; case 'L': out=POSE_L; return true;
case 'M': out=POSE_M; return true; case 'N': out=POSE_N; return true; case 'O': out=POSE_O; return true;
      case 'P': out=POSE_P; return true; case 'Q': out=POSE_Q; return true; case 'R': out=POSE_R; return true;
      case 'S': out=POSE_S; return true; case 'T': out=POSE_T; return true; case 'U': out=POSE_U; return true;
      case 'V': out=POSE_V; return true; case 'W': out=POSE_W; return true; case 'X': out=POSE_X; return true;
      case 'Y': out=POSE_Y; return true; case 'Z': out=POSE_Z_BASE; return true;
    }
  } else if (c>='0' && c<='9'){
    switch(c){
      case '0': out=POSE_0; return true; case '1': out=POSE_1; return true; case '2': out=POSE_2; return true;
      case '3': out=POSE_3; return true; case '4': out=POSE_4; return true; case '5': out=POSE_5; return true;
      case '6': out=POSE_6; return true; case '7': out=POSE_7; return true; case '8': out=POSE_8; return true;
      case '9': out=POSE_9; return true;
    }
  } else if (c==' ') { out=POSE_OPEN_HAND; return true; }
  return false;
}

void performChar(char c){
  Pose p; if(!poseForChar(c,p)) return;

  // 1) tới pose theo thứ tự TIẾN
  slewToOrdered_Forward(p);
  settleWait(INTER_POSE_MS);

  // 2) nét động cho J/Z
  if (c=='J'){
    wristSweep(curW, WRIST_SWEEP1, 2, 10);
    wristSweep(WRIST_SWEEP1, WRIST_LEFT, 2, 10);
    wristSweep(WRIST_LEFT, p.W, 2, 10);
  } else if (c=='Z'){
    wristSweep(curW, WRIST_SWEEP2, 2, 10);
    wristSweep(WRIST_SWEEP2, WRIST_LEFT, 2, 10);
    wristSweep(WRIST_LEFT, p.W, 2, 10);
  }

  // 3) về Home giữa các ký tự
  goDefault();
}

// -------------------- Khởi động / Vòng lặp --------------------
void powerOnHome(){
  goDefault();
}

// “nhá” cổ tay lúc khởi động để xác nhận servo có xung
void wristHello(){
  int bak = curW;
  wristSweep(curW, WRIST_RIGHT, 2, 8);
  wristSweep(WRIST_RIGHT, WRIST_LEFT, 2, 8);
  wristSweep(WRIST_LEFT, bak, 2, 8);
}

void flushInputs(){
  while (Serial.available()) Serial.read();
  #if USE_BT
    while (BT.available()) BT.read();
  #endif
}

void setup(){
  pinMode(LED_BUILTIN, OUTPUT);
  attachAll();

  // set vị trí hiện tại = OPEN_HAND
  curT=POSE_OPEN_HAND.T; curI=POSE_OPEN_HAND.I; curM=POSE_OPEN_HAND.M;
  curR=POSE_OPEN_HAND.R; curP=POSE_OPEN_HAND.P; curW=POSE_OPEN_HAND.W;
  writeAll(curT,curI,curM,curR,curP,curW);
  delay(300);

  Serial.begin(9600);
  #if USE_BT
    BT.begin(BT_BAUD);
  #endif

  flushInputs();

  Serial.println(F("Khoi dong... dua ve Home"));
  powerOnHome();
  Serial.println(F("Wrist hello..."));
  wristHello();
  Serial.println(F("San sang. Gửi ky tu (USB/BT)."));

  lastCharMs = millis();
}

void loop(){
  // heartbeat LED để biết loop đang chạy
  static unsigned long hb = 0;
  if (millis() - hb > 500) {
    hb = millis();
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
  }

  serviceIO();

  if (!busy && lineReady){
    busy = true;

    char localBuf[128];
size_t n = (readyLen > sizeof(localBuf)-1) ? sizeof(localBuf)-1 : readyLen;
    memcpy(localBuf, readyBuf, n);
    localBuf[n] = '\0';
    lineReady = false;
    readyLen  = 0;

    processBufferC(localBuf, n);

    busy = false;
  }
}

// ====== XỬ LÝ CHUỖI ======
void processBufferC(const char* buf, size_t len){
  goDefault();

  Serial.print(F("RX: \""));
  for (size_t i=0;i<len;i++) Serial.print((char)buf[i]);
  Serial.println(F("\""));

  for (size_t i=0;i<len;i++){
    performChar(buf[i]);
    unsigned long t0=millis(); 
    while(millis()-t0<(unsigned long)INTER_CHAR_MS) serviceIO();
  }

  goDefault();
}