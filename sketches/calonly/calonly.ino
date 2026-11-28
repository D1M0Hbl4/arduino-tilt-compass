/*
  calonly.ino — калибровка магнитометра-клона 0x2C без команд
  ------------------------------------------------------------
  Запускается сама: 3 секунды ожидания и 30 секунд сбора данных.
  В это время плату надо вращать во всех плоскостях.

  Считает по каждой оси смещение (середина диапазона) и масштаб
  (приведение радиусов к общему среднему), затем пишет их в EEPROM
  в том же формате, что и tilt_compass.ino, поэтому основной скетч
  подхватит результат сразу после прошивки.

  После калибровки печатает уже выправленный вектор — по нему видно,
  стало ли поле ровным и реагирует ли оно на поворот.
*/

#include <Wire.h>
#include <EEPROM.h>

const uint8_t MAG_ADDR = 0x2C;
const uint16_t WAIT_MS = 3000;
const uint32_t MAX_MS  = 600000;   // максимум ожидания вращения: 10 минут
const float    NEED_RANGE = 600.0f; // какого размаха по каждой оси достаточно

struct MagCal {
  uint32_t magic;
  float    offset[3];
  float    scale[3];
};
const uint32_t CAL_MAGIC = 0x4D414731UL;
MagCal cal;

float mn[3], mx[3];

bool wr(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MAG_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool readMagRaw(float v[3]) {
  Wire.beginTransmission(MAG_ADDR);
  Wire.write((uint8_t)0x01);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MAG_ADDR, (uint8_t)6) != 6) return false;
  uint8_t b[6];
  for (uint8_t i = 0; i < 6; i++) b[i] = Wire.read();
  v[0] = (int16_t)(b[0] | (b[1] << 8));
  v[1] = (int16_t)(b[2] | (b[3] << 8));
  v[2] = (int16_t)(b[4] | (b[5] << 8));
  return true;
}

void setup() {
  Serial.begin(115200);
  while (!Serial) {}
  delay(200);

  Wire.begin();
  Wire.setClock(100000);
  delay(10);

  Serial.println();
  Serial.println(F("=== Калибровка магнитометра 0x2C ==="));

  Wire.beginTransmission(MAG_ADDR);
  if (Wire.endTransmission() != 0) {
    Serial.println(F("0x2C не отвечает."));
    while (true) delay(1000);
  }
  wr(0x0B, 0x01); delay(5);
  wr(0x0A, 0x01); delay(5);
  wr(0x09, 0x1D); delay(50);

  Serial.print(F("Начинаю через "));
  Serial.print(WAIT_MS / 1000);
  Serial.println(F(" с. ВРАЩАЙТЕ ПЛАТУ ВО ВСЕХ ПЛОСКОСТЯХ."));
  delay(WAIT_MS);

  for (uint8_t i = 0; i < 3; i++) { mn[i] = 1e9f; mx[i] = -1e9f; }

  uint32_t t0 = millis();
  uint32_t tPrint = 0;
  uint32_t samples = 0;

  Serial.println(F("Сбор данных пошёл. Вращайте плату, пока не наберётся размах."));

  while (millis() - t0 < MAX_MS) {
    float v[3];
    if (readMagRaw(v)) {
      samples++;
      for (uint8_t i = 0; i < 3; i++) {
        if (v[i] < mn[i]) mn[i] = v[i];
        if (v[i] > mx[i]) mx[i] = v[i];
      }
    }

    const float rx = mx[0] - mn[0];
    const float ry = mx[1] - mn[1];
    const float rz = mx[2] - mn[2];

    const float rmin = fminf(rx, fminf(ry, rz));
    const float rmax = fmaxf(rx, fmaxf(ry, rz));

    // мало размаха — плохо; сильно разные размахи по осям — тоже плохо,
    // значит какую-то ось не докрутили до вертикали
    if (rmin > NEED_RANGE && rmax < 1.2f * rmin) break;

    if (millis() - tPrint > 3000) {
      tPrint = millis();
      Serial.print(F("  размах: X "));
      Serial.print(rx, 0);
      Serial.print(F(" Y "));
      Serial.print(ry, 0);
      Serial.print(F(" Z "));
      Serial.print(rz, 0);
      Serial.print(F("   нужно все > "));
      Serial.print(NEED_RANGE, 0);
      Serial.print(F(" и ровно, сейчас разница "));
      if (rmin > 1.0f) Serial.print(100.0f * (rmax / rmin - 1.0f), 0);
      else Serial.print(0);
      Serial.println(F("%"));
    }
    delay(5);
  }

  Serial.print(F("Отсчётов собрано: "));
  Serial.println(samples);

  float r[3], avg = 0.0f;
  for (uint8_t i = 0; i < 3; i++) {
    r[i] = (mx[i] - mn[i]) * 0.5f;
    avg += r[i];
  }
  avg /= 3.0f;

  if (avg < 20.0f) {
    Serial.println(F("ОШИБКА: поле почти не менялось, плату не вращали."));
    Serial.println(F("Калибровка не сохранена."));
    while (true) delay(1000);
  }

  Serial.println(F("Итог по осям (смещение / радиус):"));
  for (uint8_t i = 0; i < 3; i++) {
    cal.offset[i] = (mx[i] + mn[i]) * 0.5f;
    cal.scale[i]  = (r[i] > 1e-6f) ? (avg / r[i]) : 1.0f;
    Serial.print(F("  "));
    Serial.print("XYZ"[i]);
    Serial.print(F(": смещение "));
    Serial.print(cal.offset[i], 0);
    Serial.print(F("  радиус "));
    Serial.print(r[i], 0);
    Serial.print(F("  масштаб "));
    Serial.println(cal.scale[i], 2);
  }
  cal.magic = CAL_MAGIC;
  EEPROM.put(0, cal);
  Serial.println(F("Калибровка записана в EEPROM."));
  Serial.println(F("Дальше идёт выправленный вектор: оборот платы должен его крутить."));
  Serial.println();
}

void loop() {
  float v[3];
  if (!readMagRaw(v)) { delay(200); return; }

  float c[3];
  for (uint8_t i = 0; i < 3; i++) c[i] = (v[i] - cal.offset[i]) * cal.scale[i];

  Serial.print(F("выправлено X "));
  Serial.print(c[0], 0);
  Serial.print(F("  Y "));
  Serial.print(c[1], 0);
  Serial.print(F("  Z "));
  Serial.print(c[2], 0);
  Serial.print(F("  |M| "));
  Serial.println(sqrt(c[0] * c[0] + c[1] * c[1] + c[2] * c[2]), 0);

  delay(200);
}
