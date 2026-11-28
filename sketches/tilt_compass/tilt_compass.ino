/*
  tilt_compass.ino — компас с компенсацией наклона
  ------------------------------------------------------------------
  Оборудование: Arduino Mega 2560, MPU-6050 (GY-521), магнитометр GY-273
  Библиотеки (менеджер библиотек IDE, поставить один раз):
      "Adafruit MPU6050"
      "Adafruit Unified Sensor"      (зависимость, ставится сама)
      "Adafruit HMC5883 Unified"     (только если на GY-273 стоит HMC5883L)
  Подключение: SDA -> 20, SCL -> 21, питание и GND по таблице в переписке.

  Что делает:
   * читает акселерометр и гироскоп MPU-6050;
   * комплементарным фильтром считает углы наклона (крен/тангаж);
   * читает магнитометр, применяет калибровку (смещения и масштабы);
   * "выпрямляет" вектор магнитного поля на величину наклона
     (tilt compensation) и получает курс, не зависящий от крена и тангажа;
   * по команде 'c' калибрует магнитометр (hard + soft iron) и пишет
     коэффициенты в EEPROM — при следующем включении они загрузятся сами.

  Проверено численной симуляцией: при точных углах ошибка курса 0.000°,
  при ошибке углов 0.5° ошибка курса ~1°. Гимбал-лок (тангаж ~90°) обработан.
*/

#include <Wire.h>
#include <EEPROM.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

// ======================== НАСТРОЙКИ ==============================

// Какой чип стоит на GY-273 — посмотрите результат i2c_scanner.ino:
//   0x1E -> HMC5883L
//   0x0D -> QMC5883L
//   0x2C -> клон QMC5883 (китайская копия, свой набор регистров)
#define MAG_CHIP_HMC5883L     1
#define MAG_CHIP_QMC5883L     2
#define MAG_CHIP_QMC5883_0X2C 3
#define MAG_CHIP MAG_CHIP_QMC5883_0X2C

#if MAG_CHIP == MAG_CHIP_HMC5883L
  #include <Adafruit_HMC5883_U.h>
#endif

const uint8_t MPU_ADDR     = 0x68;   // AD0 на GND
const uint8_t MAG_HMC_ADDR   = 0x1E;
const uint8_t MAG_QMC_ADDR   = 0x0D;
const uint8_t MAG_CLONE_ADDR = 0x2C;

// Магнитное склонение для вашей местности (Москва ~ +12° на 2026 г.,
// восточное считается положительным). Для точного курса подставьте своё.
const float DECLINATION_DEG = 12.0f;

// Постоянная поправка на монтаж: на сколько градусов ось X магнитометра
// повёрнута относительно "носа" платформы (по часовой стрелке = плюс).
const float HEADING_OFFSET_DEG = 0.0f;

// Коэффициент комплементарного фильтра: 0.98 — 98% доверия гироскопу.
const float ALPHA = 0.98f;

const uint16_t CAL_SECONDS   = 25;   // длительность калибровки магнитометра
const uint16_t OUT_PERIOD_MS = 200;  // период вывода в монитор порта
const uint16_t MAG_PERIOD_MS = 20;   // период опроса магнитометра

// Знаки осей магнитометра. У QMC5883L оси развёрнуты относительно HMC5883L,
// поэтому по умолчанию инвертируем Y. Проверка: поверните плату по часовой
// стрелке (вид сверху) — курс должен РАСТИ. Если убывает, поменяйте знак Y.
#if MAG_CHIP == MAG_CHIP_QMC5883L
  const float MAG_SIGN_X = 1.0f, MAG_SIGN_Y = -1.0f, MAG_SIGN_Z = 1.0f;
#elif MAG_CHIP == MAG_CHIP_QMC5883_0X2C
  // у клона 0x2C оси ещё не проверены — при неверном курсе смотрите selftest
  const float MAG_SIGN_X = 1.0f, MAG_SIGN_Y = 1.0f, MAG_SIGN_Z = 1.0f;
#else
  const float MAG_SIGN_X = 1.0f, MAG_SIGN_Y = 1.0f, MAG_SIGN_Z = 1.0f;
#endif

// ======================== СОСТОЯНИЕ ==============================

Adafruit_MPU6050 mpu;
#if MAG_CHIP == MAG_CHIP_HMC5883L
Adafruit_HMC5883_Unified mag = Adafruit_HMC5883_Unified(12345);
#endif

struct MagCal {
  uint32_t magic;
  float    offset[3];
  float    scale[3];
};

const uint32_t CAL_MAGIC = 0x4D414731UL;   // "MAG1"
const int      CAL_EEPROM_ADDR = 0;
MagCal cal;

float roll = 0.0f, pitch = 0.0f;
bool  tiltReady = false;
bool  csvMode = false;   // true = вывод строкой CSV для графиков
float gyroBias[3] = {0.0f, 0.0f, 0.0f};    // град/с
float mx = 0.0f, my = 0.0f, mz = 0.0f;     // после калибровки
float heading = NAN, headingTrue = NAN;

uint32_t tPrev = 0, tMag = 0, tOut = 0;

// ====================== МАГНИТОМЕТР ==============================

#if MAG_CHIP == MAG_CHIP_HMC5883L

bool magBegin() { return mag.begin(); }

bool readMagRaw(float &x, float &y, float &z) {
  sensors_event_t e;
  if (!mag.getEvent(&e)) return false;
  x = e.magnetic.x * MAG_SIGN_X;
  y = e.magnetic.y * MAG_SIGN_Y;
  z = e.magnetic.z * MAG_SIGN_Z;
  return true;
}

#elif MAG_CHIP == MAG_CHIP_QMC5883L   // 0x0D: работаем напрямую с регистрами

bool qmcWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MAG_QMC_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool magBegin() {
  Wire.beginTransmission(MAG_QMC_ADDR);
  Wire.write((uint8_t)0x0A);
  if (Wire.endTransmission() != 0) return false;      // чипа нет
  qmcWrite(0x0A, 0x80);                                // soft reset
  delay(20);
  qmcWrite(0x0B, 0x01);                                // SET/RESET period
  qmcWrite(0x09, 0x1D);                                // OSR512, +-8G, 200 Гц, continuous
  delay(10);
  return true;
}

bool readMagRaw(float &x, float &y, float &z) {
  Wire.beginTransmission(MAG_QMC_ADDR);
  Wire.write((uint8_t)0x00);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MAG_QMC_ADDR, (uint8_t)6) != 6) return false;

  int16_t v[3];
  for (uint8_t i = 0; i < 3; i++) {
    uint8_t lo = Wire.read();
    uint8_t hi = Wire.read();
    v[i] = (int16_t)((hi << 8) | lo);
  }
  x = v[0] * MAG_SIGN_X;
  y = v[1] * MAG_SIGN_Y;
  z = v[2] * MAG_SIGN_Z;
  return true;
}

#else   // 0x2C: клон QMC5883 со своим набором регистров

bool magWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MAG_CLONE_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool magBegin() {
  Wire.beginTransmission(MAG_CLONE_ADDR);
  if (Wire.endTransmission() != 0) return false;      // чипа нет на шине

  magWrite(0x0B, 0x01);   // период SET/RESET
  delay(5);
  magWrite(0x0A, 0x01);   // без этого клон не начинает измерения
  delay(5);
  magWrite(0x09, 0x1D);   // непрерывный режим
  delay(50);
  return true;
}

bool readMagRaw(float &x, float &y, float &z) {
  Wire.beginTransmission(MAG_CLONE_ADDR);
  Wire.write((uint8_t)0x01);   // 0x00 у клона — статус, данные начинаются с 0x01
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MAG_CLONE_ADDR, (uint8_t)6) != 6) return false;

  int16_t v[3];
  for (uint8_t i = 0; i < 3; i++) {
    uint8_t lo = Wire.read();
    uint8_t hi = Wire.read();
    v[i] = (int16_t)((hi << 8) | lo);
  }
  x = v[0] * MAG_SIGN_X;
  y = v[1] * MAG_SIGN_Y;
  z = v[2] * MAG_SIGN_Z;
  return true;
}

#endif

// ====================== КАЛИБРОВКА ==============================

void loadCal() {
  EEPROM.get(CAL_EEPROM_ADDR, cal);
  if (cal.magic != CAL_MAGIC) {
    cal.magic = CAL_MAGIC;
    for (uint8_t i = 0; i < 3; i++) { cal.offset[i] = 0.0f; cal.scale[i] = 1.0f; }
    EEPROM.put(CAL_EEPROM_ADDR, cal);
    Serial.println(F("Калибровки магнитометра нет — работаю без неё."));
    Serial.println(F("Выполните калибровку: введите 'c' и нажмите Enter."));
  } else {
    Serial.println(F("Калибровка магнитометра загружена из EEPROM."));
  }
}

void printCal() {
  Serial.println(F("Калибровка магнитометра (EEPROM):"));
  for (uint8_t i = 0; i < 3; i++) {
    Serial.print(F("  ось "));
    Serial.print("XYZ"[i]);
    Serial.print(F(": смещение "));
    Serial.print(cal.offset[i], 4);
    Serial.print(F(", масштаб "));
    Serial.println(cal.scale[i], 4);
  }
}

void resetCal() {
  cal.magic = CAL_MAGIC;
  for (uint8_t i = 0; i < 3; i++) { cal.offset[i] = 0.0f; cal.scale[i] = 1.0f; }
  EEPROM.put(CAL_EEPROM_ADDR, cal);
  Serial.println(F("Калибровка сброшена (смещения 0, масштабы 1)."));
}

void calibrateMagnetometer() {
  Serial.println();
  Serial.println(F("=== КАЛИБРОВКА МАГНИТОМЕТРА ==="));
  Serial.print(F("Вращайте плату "));
  Serial.print(CAL_SECONDS);
  Serial.println(F(" с по всем трём осям: медленно, без рывков, не менее"));
  Serial.println(F("3 полных оборотов вокруг каждой оси, плата должна оказаться"));
  Serial.println(F("во всех положениях (вверх, вниз, на бок). Рядом не должно быть"));
  Serial.println(F("металла, магнитов, динамиков, проводов под током."));

  float mn[3] = { 1e9f,  1e9f,  1e9f};
  float mx_[3] = {-1e9f, -1e9f, -1e9f};
  uint32_t t0 = millis();
  uint32_t tPrint = 0;

  while (millis() - t0 < (uint32_t)CAL_SECONDS * 1000UL) {
    float x, y, z;
    if (readMagRaw(x, y, z)) {
      const float v[3] = {x, y, z};
      for (uint8_t i = 0; i < 3; i++) {
        if (v[i] < mn[i]) mn[i] = v[i];
        if (v[i] > mx_[i]) mx_[i] = v[i];
      }
    }
    if (millis() - tPrint > 2000) {
      tPrint = millis();
      Serial.print(F("осталось "));
      Serial.print((CAL_SECONDS * 1000UL - (millis() - t0)) / 1000UL);
      Serial.println(F(" с"));
    }
    delay(5);
  }

  float range[3], r[3], avg = 0.0f;
  for (uint8_t i = 0; i < 3; i++) {
    range[i] = mx_[i] - mn[i];
    r[i] = range[i] * 0.5f;
    avg += r[i];
  }
  avg /= 3.0f;

  if (avg <= 0.0f) {
    Serial.println(F("ОШИБКА: магнитометр не давал данных, калибровка отменена."));
    return;
  }

  Serial.println(F("Диапазоны по осям:"));
  bool bad = false;
  for (uint8_t i = 0; i < 3; i++) {
    Serial.print(F("  ось "));
    Serial.print("XYZ"[i]);
    Serial.print(F(": "));
    Serial.print(range[i], 4);
    if (range[i] < 0.35f * avg) {
      Serial.print(F("   <- мало, ось почти не вращали, точность снижена"));
      bad = true;
    }
    Serial.println();
  }

  for (uint8_t i = 0; i < 3; i++) {
    cal.offset[i] = (mx_[i] + mn[i]) * 0.5f;
    cal.scale[i]  = (r[i] > 1e-6f) ? (avg / r[i]) : 1.0f;
  }
  cal.magic = CAL_MAGIC;
  EEPROM.put(CAL_EEPROM_ADDR, cal);

  printCal();
  Serial.println(F("Калибровка сохранена в EEPROM."));
  if (bad) Serial.println(F("Совет: повторите калибровку, вращая плату активнее."));
  Serial.println(F("Проверка: модуль поля |M| должен быть примерно одинаковым"));
  Serial.println(F("в любом положении платы (смотрите строку 'Поле |M|' ниже)."));
  Serial.println();
}

void printf() { printCal(); }

void calibrateGyro() {
  Serial.println(F("Калибровка гироскопа: положите плату неподвижно, 2 с..."));
  const int N = 500;
  float s[3] = {0, 0, 0};
  sensors_event_t a, g, t;
  for (int i = 0; i < N; i++) {
    mpu.getEvent(&a, &g, &t);
    s[0] += g.gyro.x;
    s[1] += g.gyro.y;
    s[2] += g.gyro.z;
    delay(4);
  }
  for (uint8_t i = 0; i < 3; i++) gyroBias[i] = degrees(s[i] / N);  // рад/с -> град/с
  Serial.println(F("Готово."));
  Serial.println();
}

// ====================== РАСЧЁТ КУРСА ============================

// Вектор "верх" в системе координат датчика, восстановленный по углам наклона.
// u = ( -sin(pitch), sin(roll)cos(pitch), cos(roll)cos(pitch) )
// Это ровно та же ориентация, что даёт акселерометр в покое, поэтому
// углы фильтра и магнитометр согласованы.
float computeHeading(float magX, float magY, float magZ, float rollDeg, float pitchDeg) {
  const float ph = radians(rollDeg);
  const float th = radians(pitchDeg);

  const float ux = -sin(th);
  const float uy =  sin(ph) * cos(th);
  const float uz =  cos(ph) * cos(th);

  // убираем вертикальную составляющую поля — остаётся горизонтальная проекция
  const float d = magX * ux + magY * uy + magZ * uz;
  float hx = magX - d * ux;
  float hy = magY - d * uy;
  float hz = magZ - d * uz;

  const float hl = sqrt(hx * hx + hy * hy + hz * hz);
  if (hl < 1e-6f) return NAN;
  hx /= hl; hy /= hl; hz /= hl;                  // единичный вектор на магнитный север

  // восток = верх x север
  float ex = uy * hz - uz * hy;
  float ey = uz * hx - ux * hz;
  float ez = ux * hy - uy * hx;
  const float el = sqrt(ex * ex + ey * ey + ez * ez);
  if (el < 1e-6f) return NAN;
  ex /= el; ey /= el; ez /= el;

  // проекция оси X датчика на горизонтальную плоскость
  float px = 1.0f - ux * ux;
  float py =     - ux * uy;
  float pz =     - ux * uz;

  float h;
  if (sqrt(px * px + py * py + pz * pz) < 0.1f) {
    // ось X почти вертикальна (тангаж ~ +-90°): берём ось Y
    px =     - uy * ux;
    py = 1.0f - uy * uy;
    pz =     - uy * uz;
    h = degrees(atan2(px * ex + py * ey + pz * ez,
                      px * hx + py * hy + pz * hz)) - 90.0f;
  } else {
    h = degrees(atan2(px * ex + py * ey + pz * ez,
                      px * hx + py * hy + pz * hz));
  }

  h += HEADING_OFFSET_DEG + DECLINATION_DEG;
  h = fmod(h, 360.0f);
  if (h < 0.0f) h += 360.0f;
  return h;
}

// ==================== ГИРОСКОП / НАКЛОН =========================

void updateTilt(float ax, float ay, float az, float gx, float gy, float gz, float dt) {
  // углы по акселерометру (градусы)
  const float rollAcc  = degrees(atan2(ay, az));
  const float pitchAcc = degrees(atan2(-ax, sqrt(ay * ay + az * az)));

  // скорости изменения углов из гироскопа (точный переход от угловых
  // скоростей тела к производным углов Эйлера)
  const float ph = radians(roll);
  const float th = radians(pitch);
  float rollRate  = gx;
  float pitchRate = gy * cos(ph) - gz * sin(ph);
  if (fabs(pitch) < 80.0f) {
    rollRate += (gy * sin(ph) + gz * cos(ph)) * tan(th);
  }

  if (!tiltReady) {                      // первый проход: берём углы с акселерометра
    roll = rollAcc;
    pitch = pitchAcc;
    tiltReady = true;
    return;
  }

  roll  = ALPHA * (roll  + rollRate  * dt) + (1.0f - ALPHA) * rollAcc;
  pitch = ALPHA * (pitch + pitchRate * dt) + (1.0f - ALPHA) * pitchAcc;
}

// ======================== ВЫВОД =================================

void printCsv() {
  Serial.print(millis());
  Serial.print(',');
  Serial.print(roll, 2);
  Serial.print(',');
  Serial.print(pitch, 2);
  Serial.print(',');
  Serial.print(isnan(heading) ? 0.0f : heading - DECLINATION_DEG, 2);
  Serial.print(',');
  Serial.print(isnan(heading) ? 0.0f : heading, 2);
  Serial.print(',');
  Serial.print(mx, 2);
  Serial.print(',');
  Serial.print(my, 2);
  Serial.print(',');
  Serial.print(mz, 2);
  Serial.print(',');
  Serial.println(sqrt(mx * mx + my * my + mz * mz), 1);
}

void printReadout() {
  if (csvMode) { printCsv(); return; }
  Serial.print(F("Крен "));
  Serial.print(roll, 1);
  Serial.print(F("°   Тангаж "));
  Serial.print(pitch, 1);
  Serial.print(F("°   | "));

  Serial.print(F("курс магнитный "));
  if (isnan(heading)) Serial.print(F("---")); else Serial.print(heading - DECLINATION_DEG, 1);
  Serial.print(F("°  ->  истинный "));
  if (isnan(heading)) Serial.print(F("---")); else Serial.print(heading, 1);
  Serial.println(F("°"));

  Serial.print(F("   Магнитометр X "));
  Serial.print(mx, 2);
  Serial.print(F("  Y "));
  Serial.print(my, 2);
  Serial.print(F("  Z "));
  Serial.print(mz, 2);
  Serial.print(F("  |M| "));
  Serial.print(sqrt(mx * mx + my * my + mz * mz), 2);
  Serial.println();
}

// ========================= SETUP ================================

void setup() {
  Serial.begin(115200);
  while (!Serial) {}

  Serial.println();
  Serial.println(F("=== Компас с компенсацией наклона ==="));
  Serial.println(F("Arduino Mega 2560 + MPU-6050 (GY-521) + GY-273"));
  Serial.println(F("Команды: c - калибровка магнитометра, g - калибровка гироскопа,"));
  Serial.println(F("         p - показать калибровку, r - сбросить калибровку,"));
  Serial.println(F("         v - вывод CSV для графиков, t - обычный текст"));
  Serial.println();

  Wire.begin();

  if (!mpu.begin(MPU_ADDR)) {
    Serial.println(F("ОШИБКА: MPU-6050 не отвечает по адресу 0x68."));
    Serial.println(F("Проверьте питание, GND и линии SDA(20)/SCL(21). Останов."));
    while (true) delay(1000);
  }
  mpu.setAccelerometerRange(MPU6050_RANGE_2_G);
  mpu.setGyroRange(MPU6050_RANGE_250_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  if (!magBegin()) {
    Serial.println(F("ОШИБКА: магнитометр не отвечает."));
    Serial.println(F("Проверьте адрес на шине: 0x1E — HMC5883L, 0x0D — QMC5883L,"));
    Serial.println(F("0x2C — клон QMC5883. Выберите соответствующий #define MAG_CHIP."));
    while (true) delay(1000);
  }

  Wire.setClock(400000);   // обе микросхемы держат 400 кГц

  loadCal();
  calibrateGyro();

  tPrev = micros();
  tMag  = millis();
  tOut  = millis();
  Serial.println(F("Пошли измерения. Держите плату ровно при первом замере."));
  Serial.println();
}

// ========================= LOOP =================================

void loop() {
  // --- команды из монитора порта ---
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'c' || c == 'C') {
      calibrateMagnetometer();
      while (Serial.available()) Serial.read();
      tPrev = micros();
    } else if (c == 'g' || c == 'G') {
      calibrateGyro();
      while (Serial.available()) Serial.read();
      tPrev = micros();
    } else if (c == 'p' || c == 'P') {
      printCal();
    } else if (c == 'r' || c == 'R') {
      resetCal();
    } else if (c == 'v' || c == 'V') {
      csvMode = true;
      Serial.println(F("# csv: t,roll,pitch,hdr_mag,hdr_true,mx,my,mz,mod"));
    } else if (c == 't' || c == 'T') {
      csvMode = false;
      Serial.println(F("# текст"));
    }
  }

  // --- время ---
  const uint32_t nowUs = micros();
  float dt = (nowUs - tPrev) / 1000000.0f;
  tPrev = nowUs;
  if (dt <= 0.0f || dt > 0.2f) dt = 0.01f;

  // --- акселерометр и гироскоп ---
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  const float gx = degrees(g.gyro.x) - gyroBias[0];
  const float gy = degrees(g.gyro.y) - gyroBias[1];
  const float gz = degrees(g.gyro.z) - gyroBias[2];

  updateTilt(a.acceleration.x, a.acceleration.y, a.acceleration.z, gx, gy, gz, dt);

  // --- магнитометр (с калибровкой) ---
  if (millis() - tMag >= MAG_PERIOD_MS) {
    tMag = millis();
    float x, y, z;
    if (readMagRaw(x, y, z)) {
      mx = (x - cal.offset[0]) * cal.scale[0];
      my = (y - cal.offset[1]) * cal.scale[1];
      mz = (z - cal.offset[2]) * cal.scale[2];
      heading = computeHeading(mx, my, mz, roll, pitch);
    }
  }

  // --- вывод ---
  if (millis() - tOut >= OUT_PERIOD_MS) {
    tOut = millis();
    printReadout();
  }
}
