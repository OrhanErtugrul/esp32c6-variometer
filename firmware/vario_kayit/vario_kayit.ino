// =============================================================
//  Varyometre Proje - Adim 5: Ekran + TF karta ucus kaydi (CSV)
//  Kart   : Waveshare ESP32-C6-Touch-LCD-1.9 (ST7789 170x320)
//  Sensor : MPU6050 (0x68) + BMP180 (0x77)  |  I2C: SDA=18, SCL=8
//
//  Mimari (AHRS projesindeki gibi):
//   * sensorTask (FreeRTOS, oncelik 5, 200 Hz): IMU + Madgwick + Kalman tahmin,
//     ~37 Hz barometre + Kalman duzeltme
//   * loop(): ekran ~25 FPS
//   * Kayit: sensor gorevi her barometre olcumunde bir ornegi FreeRTOS
//     kuyruguna atar, loop() kuyrugu bosaltip TF karta CSV olarak yazar
//     (SD yazmasi yavas olabilir -> asla sensor gorevinde yapilmaz)
//  BOOT kisa bas : kaydi baslat / durdur  (her kayit yeni dosya: /VARIO_001.CSV ...)
//  BOOT uzun bas : yuksekligi sifirla (bulundugun yer = 0 m)
// =============================================================
#include <Wire.h>
#include <math.h>
#include <Arduino_GFX_Library.h>
#include <SPI.h>
#include <SD.h>

const int SDA_PIN = 18, SCL_PIN = 8;
const uint8_t BMP = 0x77, MPU = 0x68;
const uint8_t OSS = 3;
const float G = 9.80665f;
const int BTN_BOOT = 9;
const bool SERIAL_PLOT = true;   // Seri Cizici'ye Baro/Kalman/Hiz yaz

// Paylasilan durum tipi. Arduino IDE fonksiyon bildirimlerini otomatik olarak
// dosyanin basina ekledigi icin, fonksiyonlarda kullanilan tipler en ustte tanimlanmali.
// Kayit ornegi (sensor gorevi -> kuyruk -> loop -> TF kart)
struct LogSample { uint32_t ms; float baro, h, v, aUp, bias; };

struct VarioState { float h, v, tempC, baroHz, imuHz, baroAlt; uint32_t stalls; };

// ---- Kalman ayarlari ----
const float SIGMA_A    = 0.30f;
const float SIGMA_B    = 0.01f;
const float SIGMA_BARO = 0.40f;

// ---- IMU ----
const float ACC_LSB  = 4096.0f;
const float GYRO_LSB = 32.8f;
const float BETA     = 0.05f;

// ---- Ekran ----
const int LCD_MOSI = 4, LCD_SCLK = 5, LCD_CS = 7, LCD_DC = 6, LCD_RST = 14, LCD_BL = 15;
// TF kart ekranla ayni SPI hattini paylasiyor (MOSI=4, CLK=5), ayri CS ile
const int SD_MISO = 19, SD_CS = 20;
// MISO'yu burada veriyoruz: SPI hattini ekran baslatiyor, SD de ayni hatti kullanacak
Arduino_DataBus *bus = new Arduino_HWSPI(LCD_DC, LCD_CS, LCD_SCLK, LCD_MOSI, SD_MISO);
Arduino_GFX *panel = new Arduino_ST7789(bus, LCD_RST, 1 /*yatay*/, true /*IPS*/, 170, 320, 35, 0, 35, 0);
Arduino_Canvas *gfx = new Arduino_Canvas(320, 170, panel);

const uint16_t C_WHITE = 0xFFFF, C_BLACK = 0x0000;
const uint16_t C_GREEN = RGB565(40, 210, 80);
const uint16_t C_RED   = RGB565(230, 50, 50);
const uint16_t C_GRAY  = RGB565(110, 110, 110);
const uint16_t C_DGRAY = RGB565(45, 45, 45);
const uint16_t C_YELLOW = RGB565(255, 220, 0);

// Kalibrasyon katsayilari (EEPROM'dan okunur)
// Not: veri sayfasindaki B1/B2, Arduino.nun B1 (=0b1) tanimiyla cakistigi icin CB1/CB2 adini aldi
int16_t AC1, AC2, AC3, CB1, CB2, MB, MC, MD;
uint16_t AC4, AC5, AC6;

// ---------- I2C (adres parametreli: hem BMP180 hem MPU6050) ----------
void wr8a(uint8_t dev, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(dev);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

bool rdNa(uint8_t dev, uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(dev);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(dev, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

void wr8(uint8_t reg, uint8_t val) { wr8a(BMP, reg, val); }
bool rdN(uint8_t reg, uint8_t *buf, uint8_t n) { return rdNa(BMP, reg, buf, n); }

int16_t rd16(uint8_t reg) {
  uint8_t b[2];
  rdN(reg, b, 2);
  return (int16_t)((b[0] << 8) | b[1]);
}

bool bmpInit() {
  uint8_t id;
  if (!rdN(0xD0, &id, 1) || id != 0x55) {
    Serial.printf("BMP180 bulunamadi (id=0x%02X)\n", id);
    return false;
  }
  AC1 = rd16(0xAA); AC2 = rd16(0xAC); AC3 = rd16(0xAE);
  AC4 = (uint16_t)rd16(0xB0); AC5 = (uint16_t)rd16(0xB2); AC6 = (uint16_t)rd16(0xB4);
  CB1 = rd16(0xB6); CB2 = rd16(0xB8);
  MB = rd16(0xBA); MC = rd16(0xBC); MD = rd16(0xBE);
  if (false) Serial.printf("Katsayilar: AC1=%d AC2=%d AC3=%d AC4=%u AC5=%u AC6=%u CB1=%d CB2=%d MB=%d MC=%d MD=%d\n",
                AC1, AC2, AC3, AC4, AC5, AC6, CB1, CB2, MB, MC, MD);
  return true;
}

// ---------- Veri sayfasi kompanzasyonu (Bosch BMP180, bolum 3.5) ----------
int32_t B5;  // sicaklik hesabindan basinca tasinir

float compTemp(int32_t UT) {  // derece C
  int32_t X1 = ((UT - (int32_t)AC6) * (int32_t)AC5) >> 15;
  int32_t X2 = ((int32_t)MC << 11) / (X1 + MD);
  B5 = X1 + X2;
  return ((B5 + 8) >> 4) / 10.0f;
}

int32_t compPress(int32_t UP) {  // Pa
  int32_t B6 = B5 - 4000;
  int32_t X1 = ((int32_t)CB2 * ((B6 * B6) >> 12)) >> 11;
  int32_t X2 = ((int32_t)AC2 * B6) >> 11;
  int32_t X3 = X1 + X2;
  int32_t B3 = ((((int32_t)AC1 * 4 + X3) << OSS) + 2) / 4;
  X1 = ((int32_t)AC3 * B6) >> 13;
  X2 = ((int32_t)CB1 * ((B6 * B6) >> 12)) >> 16;
  X3 = ((X1 + X2) + 2) >> 2;
  uint32_t B4 = ((uint32_t)AC4 * (uint32_t)(X3 + 32768)) >> 15;
  uint32_t B7 = ((uint32_t)UP - B3) * (uint32_t)(50000UL >> OSS);
  int32_t p = (B7 < 0x80000000UL) ? (int32_t)((B7 * 2) / B4) : (int32_t)((B7 / B4) * 2);
  X1 = (p >> 8) * (p >> 8);
  X1 = (X1 * 3038) >> 16;
  X2 = (-7357 * p) >> 16;
  return p + ((X1 + X2 + 3791) >> 4);
}

// ---------- Bloklamayan durum makinesi ----------
enum BmpState { START_T, WAIT_T, START_P, WAIT_P };
BmpState st = START_T;
uint32_t tReady;
float tempC = 0;
int pCount = 0;

// Yeni basinc olcumu hazirsa true doner
bool bmpUpdate(int32_t &pressPa) {
  uint32_t now = millis();
  switch (st) {
    case START_T:
      wr8(0xF4, 0x2E);
      tReady = now + 5;
      st = WAIT_T;
      break;
    case WAIT_T:
      if ((int32_t)(now - tReady) >= 0) {
        uint8_t b[2];
        rdN(0xF6, b, 2);
        tempC = compTemp((b[0] << 8) | b[1]);
        st = START_P;
      }
      break;
    case START_P:
      wr8(0xF4, 0x34 + (OSS << 6));
      tReady = now + 2 + (3 << OSS) + 1;  // OSS=3 -> ~26 ms
      st = WAIT_P;
      break;
    case WAIT_P:
      if ((int32_t)(now - tReady) >= 0) {
        uint8_t b[3];
        rdN(0xF6, b, 3);
        int32_t UP = (((int32_t)b[0] << 16) | ((int32_t)b[1] << 8) | b[2]) >> (8 - OSS);
        pressPa = compPress(UP);
        // Sicaklik yavas degisir: her 20 basinc olcumunde bir yenile
        st = (++pCount % 20 == 0) ? START_T : START_P;
        return true;
      }
      break;
  }
  return false;
}

float altitudeM(float p, float p0) {
  return 44330.0f * (1.0f - powf(p / p0, 0.190295f));
}

// =============================================================
//  MPU6050
// =============================================================
float gbx = 0, gby = 0, gbz = 0;  // jiroskop sapmasi (LSB)

bool mpuInit() {
  uint8_t id = 0;
  rdNa(MPU, 0x75, &id, 1);
  if (id != 0x68) { Serial.printf("MPU6050 bulunamadi (id=0x%02X)\n", id); return false; }
  wr8a(MPU, 0x6B, 0x00);  // uyandir
  delay(50);
  wr8a(MPU, 0x1A, 0x03);  // DLPF ~44 Hz
  wr8a(MPU, 0x1B, 0x10);  // jiro +-1000 dps
  wr8a(MPU, 0x1C, 0x10);  // ivme +-8 g
  return true;
}

void mpuRaw(int16_t a[3], int16_t g[3]) {
  uint8_t b[14];
  rdNa(MPU, 0x3B, b, 14);
  for (int i = 0; i < 3; i++) {
    a[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
    g[i] = (int16_t)((b[8 + 2 * i] << 8) | b[9 + 2 * i]);
  }
}

// Kart hareketsizken jiro sapmasini olc (AHRS projesindeki yontem)
void measureGyroBias() {
  while (true) {
    long s[3] = {0, 0, 0};
    int16_t mn[3] = {32767, 32767, 32767}, mx[3] = {-32768, -32768, -32768};
    for (int k = 0; k < 400; k++) {
      int16_t a[3], g[3];
      mpuRaw(a, g);
      for (int i = 0; i < 3; i++) { s[i] += g[i]; mn[i] = min(mn[i], g[i]); mx[i] = max(mx[i], g[i]); }
      delay(5);
    }
    bool still = true;
    for (int i = 0; i < 3; i++) if (mx[i] - mn[i] > 200) still = false;
    if (still) { gbx = s[0] / 400.0f; gby = s[1] / 400.0f; gbz = s[2] / 400.0f; return; }
    Serial.println("Kart hareketli, jiro kalibrasyonu tekrarlaniyor...");
  }
}

// =============================================================
//  Madgwick 6 eksen (sadece egim lazim, pusula gerekmez)
// =============================================================
float q0 = 1, q1 = 0, q2 = 0, q3 = 0;

void quatFromAccel(float ax, float ay, float az) {
  float roll = atan2f(ay, az);
  float pitch = atan2f(-ax, sqrtf(ay * ay + az * az));
  float cr = cosf(roll / 2), sr = sinf(roll / 2), cp = cosf(pitch / 2), sp = sinf(pitch / 2);
  q0 = cr * cp; q1 = sr * cp; q2 = cr * sp; q3 = -sr * sp;
}

void madgwick6(float gx, float gy, float gz, float ax, float ay, float az, float dt) {
  float qd0 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
  float qd1 = 0.5f * ( q0 * gx + q2 * gz - q3 * gy);
  float qd2 = 0.5f * ( q0 * gy - q1 * gz + q3 * gx);
  float qd3 = 0.5f * ( q0 * gz + q1 * gy - q2 * gx);
  float n = sqrtf(ax * ax + ay * ay + az * az);
  if (n > 0) {
    ax /= n; ay /= n; az /= n;
    float f1 = 2 * (q1 * q3 - q0 * q2) - ax;
    float f2 = 2 * (q0 * q1 + q2 * q3) - ay;
    float f3 = 2 * (0.5f - q1 * q1 - q2 * q2) - az;
    float s0 = -2 * q2 * f1 + 2 * q1 * f2;
    float s1 =  2 * q3 * f1 + 2 * q0 * f2 - 4 * q1 * f3;
    float s2 = -2 * q0 * f1 + 2 * q3 * f2 - 4 * q2 * f3;
    float s3 =  2 * q1 * f1 + 2 * q2 * f2;
    float sn = sqrtf(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
    if (sn > 0) { qd0 -= BETA * s0 / sn; qd1 -= BETA * s1 / sn; qd2 -= BETA * s2 / sn; qd3 -= BETA * s3 / sn; }
  }
  q0 += qd0 * dt; q1 += qd1 * dt; q2 += qd2 * dt; q3 += qd3 * dt;
  float qn = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
  q0 /= qn; q1 /= qn; q2 /= qn; q3 /= qn;
}

// Govde eksenindeki ivmeyi (g) dunya dikeyine izdusur, yercekimini cikar -> m/s^2 (yukari +)
float verticalAccel(float ax, float ay, float az) {
  // Kuaterniondan govde eksenindeki "yukari" birim vektoru
  float ux = 2 * (q1 * q3 - q0 * q2);
  float uy = 2 * (q0 * q1 + q2 * q3);
  float uz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
  return (ax * ux + ay * uy + az * uz - 1.0f) * G;
}

// =============================================================
//  Kalman filtresi: x = [h, v, b]
// =============================================================
float xh = 0, xv = 0, xb = 0;
float P[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};

void kalmanPredict(float a, float dt) {
  float u = a - xb;  // sapmasi duzeltilmis ivme
  xh += xv * dt + 0.5f * u * dt * dt;
  xv += u * dt;

  // F = [[1, dt, -dt^2/2], [0, 1, -dt], [0, 0, 1]]
  float F[3][3] = {{1, dt, -0.5f * dt * dt}, {0, 1, -dt}, {0, 0, 1}};
  float FP[3][3], Pn[3][3];
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) {
      FP[i][j] = 0;
      for (int k = 0; k < 3; k++) FP[i][j] += F[i][k] * P[k][j];
    }
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) {
      Pn[i][j] = 0;
      for (int k = 0; k < 3; k++) Pn[i][j] += FP[i][k] * F[j][k];
    }
  // Surec gurultusu Q: ivme gurultusu h ve v'ye, sapma yurumesi b'ye
  float sa2 = SIGMA_A * SIGMA_A;
  float dt2 = dt * dt, dt3 = dt2 * dt, dt4 = dt3 * dt;
  Pn[0][0] += sa2 * dt4 / 4; Pn[0][1] += sa2 * dt3 / 2;
  Pn[1][0] += sa2 * dt3 / 2; Pn[1][1] += sa2 * dt2;
  Pn[2][2] += SIGMA_B * SIGMA_B * dt;
  memcpy(P, Pn, sizeof(P));
}

void kalmanUpdate(float zBaro) {
  float R = SIGMA_BARO * SIGMA_BARO;
  float y = zBaro - xh;          // yenilik (innovation)
  float S = P[0][0] + R;
  float K0 = P[0][0] / S, K1 = P[1][0] / S, K2 = P[2][0] / S;
  xh += K0 * y; xv += K1 * y; xb += K2 * y;
  float P0[3] = {P[0][0], P[0][1], P[0][2]};
  for (int j = 0; j < 3; j++) {
    P[0][j] -= K0 * P0[j];
    P[1][j] -= K1 * P0[j];
    P[2][j] -= K2 * P0[j];
  }
}

// =============================================================
//  Paylasilan durum (sensor gorevi -> ekran)
// =============================================================
VarioState shared = {0, 0, 0, 0, 0, 0, 0};
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
volatile bool rezeroReq = false;
volatile bool logging = false;
QueueHandle_t logQ;
float p0 = 0;

void sensorTask(void *) {
  TickType_t last = xTaskGetTickCount();
  uint32_t tPrev = micros(), tHz = millis();
  int baroCount = 0, imuCount = 0;
  float baroHz = 0, imuHz = 0, hOffset = 0, lastAlt = 0;
  uint32_t stalls = 0;
  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(5));  // 200 Hz
    uint32_t now = micros();
    float dt = (now - tPrev) * 1e-6f;
    tPrev = now;
    // Guvenlik: gorev bir sebeple takilirsa dev bir dt ile integral alma
    if (dt > 0.02f) { stalls++; dt = 0.005f; }
    imuCount++;

    int16_t a[3], g[3];
    mpuRaw(a, g);
    float ax = a[0] / ACC_LSB, ay = a[1] / ACC_LSB, az = a[2] / ACC_LSB;
    const float D2R = PI / 180.0f;
    madgwick6((g[0] - gbx) / GYRO_LSB * D2R, (g[1] - gby) / GYRO_LSB * D2R,
              (g[2] - gbz) / GYRO_LSB * D2R, ax, ay, az, dt);
    float aUp = verticalAccel(ax, ay, az);
    kalmanPredict(aUp, dt);

    int32_t p;
    if (bmpUpdate(p)) {
      float alt = altitudeM(p, p0);
      kalmanUpdate(alt);
      baroCount++;
      lastAlt = alt;   // Seri yazma artik bu gorevde YOK (bloklanabilir), loop() yaziyor
      if (logging) {   // kuyruk doluysa ornek atilir, gorev ASLA beklemez
        LogSample ls = {millis(), alt, xh - hOffset, xv, aUp, xb};
        xQueueSend(logQ, &ls, 0);
      }
    }
    if (millis() - tHz >= 1000) {
      baroHz = baroCount * 1000.0f / (millis() - tHz);
      imuHz = imuCount * 1000.0f / (millis() - tHz);
      baroCount = imuCount = 0;
      tHz = millis();
    }
    if (rezeroReq) { hOffset = xh; rezeroReq = false; }

    portENTER_CRITICAL(&mux);
    shared = {xh - hOffset, xv, tempC, baroHz, imuHz, lastAlt, stalls};
    portEXIT_CRITICAL(&mux);
  }
}

// =============================================================
//  Ekran
// =============================================================
const float BAR_MAX = 4.0f;              // cubuk olcegi +-4 m/s
const int BAR_X = 6, BAR_W = 30, BAR_Y0 = 8, BAR_Y1 = 162;
const int BAR_MID = (BAR_Y0 + BAR_Y1) / 2;
const float BAR_PX = (BAR_MID - BAR_Y0) / BAR_MAX;

const int CH_X = 70, CH_Y0 = 98, CH_Y1 = 166, CH_W = 246;  // hiz gecmisi grafigi
const float CH_MAX = 3.0f;
float hist[CH_W];
int histIdx = 0;

uint16_t speedColor(float v) {
  if (v > 0.1f) return C_GREEN;
  if (v < -0.1f) return C_RED;
  return C_WHITE;
}

void drawBar(float v) {
  gfx->drawRect(BAR_X - 1, BAR_Y0 - 1, BAR_W + 2, BAR_Y1 - BAR_Y0 + 2, C_GRAY);
  float vc = constrain(v, -BAR_MAX, BAR_MAX);
  int len = (int)(fabsf(vc) * BAR_PX);
  if (vc > 0) gfx->fillRect(BAR_X, BAR_MID - len, BAR_W, len, C_GREEN);
  else        gfx->fillRect(BAR_X, BAR_MID, BAR_W, len, C_RED);
  gfx->setTextSize(1);
  gfx->setTextColor(C_GRAY);
  for (int k = -4; k <= 4; k++) {
    int y = BAR_MID - (int)(k * BAR_PX);
    gfx->drawFastHLine(BAR_X + BAR_W + 1, y, (k % 2 == 0) ? 6 : 3, C_GRAY);
    if (k % 2 == 0) {
      gfx->setCursor(BAR_X + BAR_W + 9, y - 3);
      if (k > 0) gfx->print('+');
      gfx->print(k);
    }
  }
  gfx->drawFastHLine(BAR_X, BAR_MID, BAR_W, C_WHITE);
}

void drawChart() {
  gfx->drawFastHLine(CH_X, (CH_Y0 + CH_Y1) / 2, CH_W, C_DGRAY);
  gfx->drawFastVLine(CH_X - 1, CH_Y0, CH_Y1 - CH_Y0, C_DGRAY);
  float sy = (CH_Y1 - CH_Y0) / (2 * CH_MAX);
  int mid = (CH_Y0 + CH_Y1) / 2;
  int prevY = -1;
  for (int i = 0; i < CH_W; i++) {
    float v = hist[(histIdx + i) % CH_W];            // en eski -> en yeni
    int y = mid - (int)(constrain(v, -CH_MAX, CH_MAX) * sy);
    if (prevY >= 0) gfx->drawLine(CH_X + i - 1, prevY, CH_X + i, y, speedColor(v));
    prevY = y;
  }
  gfx->setTextSize(1);
  gfx->setTextColor(C_GRAY);
  gfx->setCursor(CH_X + 2, CH_Y0);
  gfx->print("son 10 sn");
}

// =============================================================
//  TF kart kaydi
// =============================================================
bool sdOk = false;
File logFile;
char logName[20] = "";
uint32_t recStart = 0, recLines = 0 , tFlush = 0;

void startLog() {
  if (!sdOk) return;
  for (int i = 1; i < 1000; i++) {   // ilk bos dosya adini bul
    snprintf(logName, sizeof(logName), "/VARIO_%03d.CSV", i);
    if (!SD.exists(logName)) break;
  }
  logFile = SD.open(logName, FILE_WRITE);
  if (!logFile) { sdOk = false; return; }
  logFile.println("t_ms,baro_m,kalman_m,kalman_v,acc_up,acc_bias");
  xQueueReset(logQ);
  recStart = tFlush = millis();
  recLines = 0;
  logging = true;
  Serial.printf("Kayit basladi: %s\n", logName);
}

void stopLog() {
  logging = false;
  LogSample ls;
  while (xQueueReceive(logQ, &ls, 0) == pdTRUE) {   // kalanlari yaz
    logFile.printf("%lu,%.3f,%.3f,%.3f,%.3f,%.4f\n", ls.ms, ls.baro, ls.h, ls.v, ls.aUp, ls.bias);
    recLines++;
  }
  logFile.close();
  Serial.printf("Kayit bitti: %s (%lu satir)\n", logName, recLines);
}

void serviceLog() {
  if (!logging) return;
  LogSample ls;
  int n = 0;
  while (n < 64 && xQueueReceive(logQ, &ls, 0) == pdTRUE) {
    logFile.printf("%lu,%.3f,%.3f,%.3f,%.3f,%.4f\n", ls.ms, ls.baro, ls.h, ls.v, ls.aUp, ls.bias);
    recLines++; n++;
  }
  if (millis() - tFlush >= 1000) {   // saniyede bir karta isle: elektrik kesilirse en fazla 1 sn kaybolur
    logFile.flush();
    tFlush = millis();
  }
}

void drawRec() {
  gfx->setTextSize(1);
  gfx->setCursor(150, 2);
  if (!sdOk) { gfx->setTextColor(C_GRAY); gfx->print("SD yok"); return; }
  if (!logging) { gfx->setTextColor(C_GRAY); gfx->print("SD hazir"); return; }
  uint32_t sec = (millis() - recStart) / 1000;
  if ((millis() / 500) % 2) gfx->fillCircle(146, 5, 3, C_RED);   // yanip sonen nokta
  gfx->setTextColor(C_RED);
  char buf[16];
  snprintf(buf, sizeof(buf), "REC %02lu:%02lu", sec / 60, sec % 60);
  gfx->print(buf);
}

void drawScreen(const VarioState &s) {
  gfx->fillScreen(C_BLACK);
  drawBar(s.v);

  // Buyuk hiz yazisi
  float v = (fabsf(s.v) < 0.05f) ? 0.0f : s.v;    // "-0.0" gorunmesin
  char buf[24];
  snprintf(buf, sizeof(buf), "%+.1f", v);
  gfx->setTextSize(5);
  gfx->setTextColor(speedColor(v));
  gfx->setCursor(78, 12);
  gfx->print(buf);
  gfx->setTextSize(2);
  gfx->setTextColor(C_WHITE);
  gfx->setCursor(78 + strlen(buf) * 30 + 6, 32);
  gfx->print("m/s");

  // Yukseklik + durum
  snprintf(buf, sizeof(buf), "Yuks %+.1f m", s.h);
  gfx->setTextSize(2);
  gfx->setTextColor(C_YELLOW);
  gfx->setCursor(78, 66);
  gfx->print(buf);
  snprintf(buf, sizeof(buf), "%.0f/%.0fHz %.1fC", s.imuHz, s.baroHz, s.tempC);
  gfx->setTextSize(1);
  gfx->setTextColor(s.stalls ? C_RED : C_GRAY);   // takilma olduysa kirmizi
  gfx->setCursor(222, 2);
  gfx->print(buf);

  drawChart();
  drawRec();
  gfx->flush();
}

void message(const char *l1, const char *l2) {
  gfx->fillScreen(C_BLACK);
  gfx->setTextSize(2);
  gfx->setTextColor(C_YELLOW);
  gfx->setCursor(10, 50);
  gfx->print(l1);
  gfx->setTextColor(C_WHITE);
  gfx->setCursor(10, 90);
  gfx->print(l2);
  gfx->flush();
}

// =============================================================
void setup() {
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);   // USB'yi okuyan yoksa bekleme, veriyi at
  pinMode(BTN_BOOT, INPUT_PULLUP);
  pinMode(LCD_BL, OUTPUT);
  digitalWrite(LCD_BL, LOW);   // DIKKAT: bu kartta arka isik LOW ile ACILIR
  if (!gfx->begin()) Serial.println("Ekran baslatilamadi!");

  message("Varyometre", "Sensorler...");
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  while (!bmpInit()) delay(1000);
  while (!mpuInit()) delay(1000);

  message("Kalibrasyon", "Kipirdatma...");
  measureGyroBias();

  float ax0 = 0, ay0 = 0, az0 = 0;
  for (int i = 0; i < 50; i++) {
    int16_t a[3], g[3]; mpuRaw(a, g);
    ax0 += a[0] / ACC_LSB; ay0 += a[1] / ACC_LSB; az0 += a[2] / ACC_LSB; delay(5);
  }
  quatFromAccel(ax0 / 50, ay0 / 50, az0 / 50);
  double ps = 0, as = 0; int pk = 0, ak = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < 2000) {
    int32_t p;
    if (bmpUpdate(p)) { ps += p; pk++; }
    int16_t a[3], g[3]; mpuRaw(a, g);
    as += verticalAccel(a[0] / ACC_LSB, a[1] / ACC_LSB, a[2] / ACC_LSB); ak++;
    delay(5);
  }
  p0 = ps / pk;
  xb = as / ak;

  // TF kart (SPI hattini ekran zaten baslatti, MISO dahil)
  sdOk = SD.begin(SD_CS, SPI, 20000000);
  Serial.println(sdOk ? "TF kart hazir" : "TF kart bulunamadi");
  logQ = xQueueCreate(256, sizeof(LogSample));   // ~9 sn'lik tampon

  for (int i = 0; i < CH_W; i++) hist[i] = 0;
  xTaskCreate(sensorTask, "sensor", 4096, nullptr, 5, nullptr);
}

void loop() {
  static uint32_t tFrame = 0, tHist = 0;
  static bool lastBtn = HIGH, longDone = false;
  static uint32_t tPress = 0;

  // BOOT: kisa basis = kayit ac/kapa, uzun basis (1.5 sn) = yuksekligi sifirla
  bool b = digitalRead(BTN_BOOT);
  if (lastBtn == HIGH && b == LOW) { tPress = millis(); longDone = false; }
  if (b == LOW && !longDone && millis() - tPress > 1500) { rezeroReq = true; longDone = true; }
  if (lastBtn == LOW && b == HIGH && !longDone && millis() - tPress > 30) {
    if (logging) stopLog(); else startLog();
  }
  lastBtn = b;

  serviceLog();   // ekran ile SD ayni SPI hattinda: ikisi de sadece loop()'tan kullaniliyor

  if (millis() - tFrame < 40) return;   // ~25 FPS
  tFrame = millis();

  VarioState s;
  portENTER_CRITICAL(&mux);
  s = shared;
  portEXIT_CRITICAL(&mux);

  // Seri Cizici: sadece tamponda yer varsa yaz (asla bloklanmasin)
  if (SERIAL_PLOT && Serial.availableForWrite() > 64)
    Serial.printf("Baro:%.2f,Kalman:%.2f,KalmanHiz:%.2f\n", s.baroAlt, s.h, s.v);

  hist[histIdx] = s.v;                  // 25 Hz x 246 nokta ~ 10 sn
  histIdx = (histIdx + 1) % CH_W;
  drawScreen(s);
}
