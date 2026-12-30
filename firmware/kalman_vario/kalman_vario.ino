// =============================================================
//  Varyometre Proje - Adim 3: Kalman filtresi (barometre + ivmeolcer)
//  Kart   : Waveshare ESP32-C6-Touch-LCD-1.9   |  I2C: SDA=18, SCL=8
//  Sensor : MPU6050 (0x68) + BMP180 (0x77) - 10 eksen modul
//
//  Fikir:
//   * Barometre: uzun vadede dogru, kisa vadede gurultulu (std ~0.4 m)
//   * Ivmeolcer: kisa vadede cok iyi, ama iki kez integral alininca kayar
//   * Kalman ikisini birlestirir -> gurultusuz VE gecikmesiz dikey hiz
//
//  Durum vektoru x = [h, v, b]
//     h = yukseklik (m), v = dikey hiz (m/s), b = ivmeolcer sapmasi (m/s^2)
//  Girdi  : dunya eksenindeki dikey ivme (Madgwick kuaternionuyla dondurulmus)
//  Olcum  : barometre yuksekligi
//
//  MODE 0 -> Seri Cizici : Baro, Kalman (m) | KalmanHiz, EMAHiz (m/s)
//  MODE 1 -> Seri Port   : her 2 sn hiz gurultusu + sapma tahmini
// =============================================================
#include <Wire.h>
#include <math.h>

const int SDA_PIN = 18, SCL_PIN = 8;
const uint8_t BMP = 0x77, MPU = 0x68;
const uint8_t OSS = 3;
const uint8_t MODE = 0;
const float G = 9.80665f;

// ---- Kalman ayarlari (ince ayar burada) ----
const float SIGMA_A    = 0.30f;  // ivme olcum gurultusu (m/s^2)  -> buyurse baroya daha cok guvenir
const float SIGMA_B    = 0.01f;  // sapmanin degisim hizi (m/s^2 / sqrt(s))
const float SIGMA_BARO = 0.40f;  // barometre gurultusu (m) - Adim 1'de olctugumuz 0.38 m

// ---- IMU ----
const float ACC_LSB  = 4096.0f;  // +-8 g
const float GYRO_LSB = 32.8f;    // +-1000 dps
const float BETA     = 0.05f;    // Madgwick kazanci
const uint32_t IMU_PERIOD_US = 5000;  // 200 Hz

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
  if (MODE == 1) Serial.printf("Katsayilar: AC1=%d AC2=%d AC3=%d AC4=%u AC5=%u AC6=%u CB1=%d CB2=%d MB=%d MC=%d MD=%d\n",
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
float p0 = 0;
float altEma = 0, prevAltEma = 0, vEma = 0;   // karsilastirma: klasik yontem
uint32_t tImu, tPrint, tStat;
double vSum = 0, vSum2 = 0; int vN = 0;

void setup() {
  Serial.begin(115200);
  delay(1500);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  while (!bmpInit()) delay(1000);
  while (!mpuInit()) delay(1000);

  if (MODE == 1) Serial.println("Kalibrasyon: karti masada sabit birak...");
  measureGyroBias();

  // Baslangic: egim, referans basinc ve ilk ivme sapmasi
  double ps = 0, as = 0; int pk = 0, ak = 0;
  float ax0 = 0, ay0 = 0, az0 = 0;
  for (int i = 0; i < 50; i++) {
    int16_t a[3], g[3]; mpuRaw(a, g);
    ax0 += a[0] / ACC_LSB; ay0 += a[1] / ACC_LSB; az0 += a[2] / ACC_LSB; delay(5);
  }
  quatFromAccel(ax0 / 50, ay0 / 50, az0 / 50);
  uint32_t t0 = millis();
  while (millis() - t0 < 2000) {
    int32_t p;
    if (bmpUpdate(p)) { ps += p; pk++; }
    int16_t a[3], g[3]; mpuRaw(a, g);
    as += verticalAccel(a[0] / ACC_LSB, a[1] / ACC_LSB, a[2] / ACC_LSB); ak++;
    delay(5);
  }
  p0 = ps / pk;
  xb = as / ak;   // durgunken olculen "sahte" dikey ivme = sapma
  if (MODE == 1) Serial.printf("Hazir. p0=%.1f Pa, ivme sapmasi=%.3f m/s^2\n", p0, xb);

  tImu = micros();
  tPrint = tStat = millis();
}

void loop() {
  // --- 200 Hz: IMU + Madgwick + Kalman tahmin ---
  uint32_t now = micros();
  if (now - tImu >= IMU_PERIOD_US) {
    float dt = (now - tImu) * 1e-6f;
    tImu = now;
    int16_t a[3], g[3];
    mpuRaw(a, g);
    float ax = a[0] / ACC_LSB, ay = a[1] / ACC_LSB, az = a[2] / ACC_LSB;
    const float D2R = PI / 180.0f;
    float gx = (g[0] - gbx) / GYRO_LSB * D2R;
    float gy = (g[1] - gby) / GYRO_LSB * D2R;
    float gz = (g[2] - gbz) / GYRO_LSB * D2R;
    madgwick6(gx, gy, gz, ax, ay, az, dt);
    kalmanPredict(verticalAccel(ax, ay, az), dt);
  }

  // --- ~37 Hz: barometre + Kalman duzeltme ---
  int32_t p;
  if (bmpUpdate(p)) {
    float alt = altitudeM(p, p0);
    kalmanUpdate(alt);

    // Klasik yontem: yuksekligi yumusat, turevini al, onu da yumusat
    altEma += 0.1f * (alt - altEma);
    float vRaw = (altEma - prevAltEma) * 37.0f;
    prevAltEma = altEma;
    vEma += 0.1f * (vRaw - vEma);

    if (MODE == 0) Serial.printf("Baro:%.2f,Kalman:%.2f,KalmanHiz:%.2f,EMAHiz:%.2f\n", alt, xh, xv, vEma);
    vSum += xv; vSum2 += xv * xv; vN++;
  }

  if (MODE == 1 && millis() - tStat >= 2000 && vN > 1) {
    double m = vSum / vN, sd = sqrt(vSum2 / vN - m * m);
    Serial.printf("# hiz ort %+.3f m/s | hiz gurultu %.3f m/s | yukseklik %.2f m | ivme sapmasi %.3f m/s^2\n",
                  m, sd, xh, xb);
    vSum = vSum2 = 0; vN = 0;
    tStat = millis();
  }
}
