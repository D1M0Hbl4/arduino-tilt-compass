/*
  Сканер шины I2C — определитель чипов на платах GY-521 и GY-273
  Плата: Arduino Mega 2560.  Вывод: 115200 бод.

  Как пользоваться:
    1. Подключите обе платы (SDA -> 20, SCL -> 21, питание, GND).
    2. Загрузите скетч, откройте монитор порта на 115200.
    3. Впишите результат в основной скетч tilt_compass.ino:
         0x68 -> MPU-6050      (это GY-521, адрес не меняется)
         0x1E -> HMC5883L      => #define MAG_CHIP MAG_CHIP_HMC5883L
         0x0D -> QMC5883L      => #define MAG_CHIP MAG_CHIP_QMC5883L
       Если видно и 0x1E, и 0x0D одновременно — на GY-273 стоит QMC5883L
       (у него есть «фантомный» ответ 0x0D), тоже ставьте QMC5883L.
       Если GY-273 не найден вообще — проверьте питание/провода и питание 3.3 В.
*/

#include <Wire.h>

void setup() {
  Wire.begin();
  Wire.setClock(100000);
  Serial.begin(115200);
  while (!Serial) {}

  Serial.println();
  Serial.println(F("=== Сканер I2C, Arduino Mega 2560 ==="));
  Serial.println(F("SDA = 20, SCL = 21"));
  Serial.println();

  byte count = 0;
  for (byte addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    byte err = Wire.endTransmission();

    if (err == 0) {
      count++;
      Serial.print(F("Найдено устройство по адресу 0x"));
      if (addr < 16) Serial.print('0');
      Serial.print(addr, HEX);
      Serial.print(F("  ("));
      Serial.print(addr);
      Serial.print(F(")  "));

      switch (addr) {
        case 0x68: Serial.println(F("<- MPU-6050 / MPU-6500 (GY-521)")); break;
        case 0x69: Serial.println(F("<- MPU-6050 с AD0 на VCC")); break;
        case 0x1E: Serial.println(F("<- HMC5883L (магнитометр GY-273)")); break;
        case 0x0D: Serial.println(F("<- QMC5883L (магнитометр GY-273, клон)")); break;
        default:   Serial.println(F("<- неизвестное устройство"));
      }
    } else if (err == 4) {
      Serial.print(F("Ошибка на адресе 0x"));
      if (addr < 16) Serial.print('0');
      Serial.print(addr, HEX);
      Serial.println(F(" (нет ответа/обрыв SDA)"));
    }
    delay(2);
  }

  Serial.println();
  if (count == 0) {
    Serial.println(F("Ничего не найдено. Проверьте: питание, GND, SDA->20, SCL->21."));
  } else {
    Serial.print(F("Всего устройств: "));
    Serial.println(count);
  }

  // Дополнительная проверка: кто именно из двух чипов магнитометра отвечает
  Wire.beginTransmission(0x1E); Wire.write(0x0A); byte e1 = Wire.endTransmission();
  Serial.print(F("Проверка HMC5883L (0x1E, регистр ID_A): "));
  Serial.println(e1 == 0 ? F("отвечает") : F("нет"));

  Wire.beginTransmission(0x0D); Wire.write(0x00); byte e2 = Wire.endTransmission();
  Serial.print(F("Проверка QMC5883L (0x0D, регистр DATA): "));
  Serial.println(e2 == 0 ? F("отвечает") : F("нет"));
  Serial.println(F("Готово. Сканирование закончено."));
}

void loop() {
}
