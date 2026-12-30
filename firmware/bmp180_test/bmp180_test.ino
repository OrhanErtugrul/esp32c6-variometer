// =============================================================
//  Varyometre Proje - Adim 1: BMP180 surucusu + gurultu olcumu
//  Kart  : Waveshare ESP32-C6-Touch-LCD-1.9   |  I2C: SDA=18, SCL=8
//  Sensor: BMP180 (0x77) - 10 eksen modulun uzerinde
//
//  Kutuphane YOK: veri sayfasindaki kompanzasyon algoritmasi elle yazildi.
//  Okuma, bloklamayan bir durum makinesiyle yapiliyor (ileride FreeRTOS
//  gorevine tasinacak, IMU'yu bekletmemesi icin).
//
//  Seri Cizici: Ham (m), Filtreli (m)  |  Seri Port'ta her 5 sn istatistik
// =============================================================
#include <Wire.h>
#include <math.h>

const int SDA_PIN = 18, SCL_PIN = 8;
const uint8_t BMP = 0x77;
const uint8_t OSS = 3;  // asiri ornekleme: 0..3 (3 = en dusuk gurultu, ~26 ms)

// 0 = Seri Cizici : sadece grafik verisi (Ham, Filtreli)
// 1 = Seri Port   : her 5 sn gurultu istatistigi
// 2 = Seri Port   : BOOT tusu ile yukseklik testi (3 sn ortalama + fark)
const uint8_t MODE = 2;
const int BTN_BOOT = 9;   // kart uzerindeki BOOT tusu (basinca LOW)

// Kalibrasyon katsayilari (EEPROM'dan okunur)
// Not: veri sayfasindaki B1/B2, Arduino.nun B1 (=0b1) tanimiyla cakistigi icin CB1/CB2 adini aldi
int16_t AC1, AC2, AC3, CB1, CB2, MB, MC, MD;
uint16_t AC4, AC5, AC6;

// ---------- I2C ----------
void wr8(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(BMP);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

bool rdN(uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(BMP);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(BMP, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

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
  if (MODE != 0) Serial.printf("Katsayilar: AC1=%d AC2=%d AC3=%d AC4=%u AC5=%u AC6=%u CB1=%d CB2=%d MB=%d MC=%d MD=%d\n",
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
float p0 = 0, altF = 0;
// istatistik
double sum = 0, sum2 = 0;
int n = 0;
uint32_t tStat = 0, tRate = 0;
int rateCount = 0;
float rateHz = 0;

void setup() {
  Serial.begin(115200);
  delay(1500);
  pinMode(BTN_BOOT, INPUT_PULLUP);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  while (!bmpInit()) delay(1000);

  // Referans basinc: ilk 2 sn ortalamasi (bu nokta = 0 m)
  if (MODE != 0) Serial.println("Referans olculuyor, kipirdatma...");
  double s = 0;
  int k = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < 2000) {
    int32_t p;
    if (bmpUpdate(p)) { s += p; k++; }
  }
  p0 = s / k;
  if (MODE != 0) Serial.printf("Referans: %.1f Pa (%d ornek), sicaklik %.1f C\n", p0, k, tempC);
  tStat = tRate = millis();
  if (MODE == 2) Serial.println("Hazir. Karti istedigin yere koy, BOOT'a bas, 3 sn kipirdatma.");
}

// --- MODE 2: BOOT'a basinca 3 sn ortalama al, oncekiyle farki yaz ---
bool   measuring = false;
double mSum = 0;
int    mN = 0, idx = 0;
uint32_t mStart = 0;
float  prevAvg = NAN;

void buttonTest(bool fresh, float alt) {
  static bool lastBtn = HIGH;
  bool b = digitalRead(BTN_BOOT);
  if (!measuring && lastBtn == HIGH && b == LOW) {
    measuring = true; mSum = 0; mN = 0; mStart = millis();
    Serial.printf("Olcum %d basladi, kipirdatma...\n", idx + 1);
  }
  lastBtn = b;
  if (measuring && fresh) { mSum += alt; mN++; }
  if (measuring && millis() - mStart >= 3000 && mN > 0) {
    measuring = false;
    float avg = mSum / mN;
    idx++;
    if (isnan(prevAvg)) Serial.printf("#%d: %.2f m (%d ornek)\n", idx, avg, mN);
    else Serial.printf("#%d: %.2f m (%d ornek) | oncekine gore fark: %+.2f m\n",
                       idx, avg, mN, avg - prevAvg);
    prevAvg = avg;
  }
}

void loop() {
  int32_t p;
  bool fresh = bmpUpdate(p);
  float altNow = fresh ? altitudeM(p, p0) : 0;
  if (MODE == 2) buttonTest(fresh, altNow);
  if (fresh) {
    float alt = altitudeM(p, p0);
    altF += 0.1f * (alt - altF);  // basit ussel ortalama (EMA)

    sum += alt; sum2 += alt * alt; n++;
    rateCount++;
    if (MODE == 0) Serial.printf("Ham:%.2f,Filtreli:%.2f\n", alt, altF);
  }

  if (millis() - tRate >= 1000) {
    rateHz = rateCount * 1000.0f / (millis() - tRate);
    rateCount = 0;
    tRate = millis();
  }
  if (MODE == 1 && millis() - tStat >= 5000 && n > 1) {
    double mean = sum / n, sd = sqrt(sum2 / n - mean * mean);
    Serial.printf("# %d olcum | ort %.2f m | gurultu (std) %.2f m | %.1f Hz | %.1f C\n",
                  n, mean, sd, rateHz, tempC);
    sum = sum2 = 0;
    n = 0;
    tStat = millis();
  }
}
