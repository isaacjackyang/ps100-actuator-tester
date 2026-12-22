/*
  PS100 致動器測試程式用的加速度計（ADXL345，SPI 接線）

  板子              取樣率      鮑率      量得到的頻率
  Arduino Uno/Nano  1600 Hz    500000    約 700 Hz 以下
  ESP32             3200 Hz    921600    約 1400 Hz 以下

  接線（ADXL345 模組 → 板子）
    VCC → 3.3V     GND → GND
    CS  → Uno 10   / ESP32 5
    SCL → Uno 13   / ESP32 18   (SCK)
    SDA → Uno 11   / ESP32 23   (MOSI)
    SDO → Uno 12   / ESP32 19   (MISO)

  注意：ADXL345 的訊號腳是 3.3V。Uno/Nano 是 5V 的板子，CS、SCL、SDA 三條要經過
  電位轉換模組（例如 74HCT125 / TXS0108 / BSS138 轉換板），直接接可能燒掉感測器。
  ESP32 本身就是 3.3V，可以直接接，建議用這個。

  輸出：每行「x,y,z」（原始值），每秒一行說明「# fs=1600 g=0.0039」。
  程式會自動找鮑率和讀說明，不用另外設定。
*/
#include <SPI.h>

#if defined(ESP32)
const uint8_t PIN_CS = 5;
const uint32_t BAUD = 921600;
const uint16_t FS = 3200;
const uint8_t RATE = 0x0F;
#else
const uint8_t PIN_CS = 10;
const uint32_t BAUD = 500000;
const uint16_t FS = 1600;
const uint8_t RATE = 0x0E;
#endif

// ADXL345：SPI 模式 3，最快 5 MHz
const SPISettings BUS(4000000, MSBFIRST, SPI_MODE3);

uint32_t sent = 0, lost = 0;

void writeReg(uint8_t reg, uint8_t v) {
  SPI.beginTransaction(BUS);
  digitalWrite(PIN_CS, LOW);
  SPI.transfer(reg);
  SPI.transfer(v);
  digitalWrite(PIN_CS, HIGH);
  SPI.endTransaction();
}

void readRegs(uint8_t reg, uint8_t *b, uint8_t n) {
  SPI.beginTransaction(BUS);
  digitalWrite(PIN_CS, LOW);
  SPI.transfer(reg | 0x80 | (n > 1 ? 0x40 : 0));
  for (uint8_t i = 0; i < n; i++) b[i] = SPI.transfer(0);
  digitalWrite(PIN_CS, HIGH);
  SPI.endTransaction();
}

uint8_t readReg(uint8_t reg) {
  uint8_t v;
  readRegs(reg, &v, 1);
  return v;
}

// 自己轉文字，比 Serial.print 快很多
char *put(char *p, int16_t v) {
  uint16_t u = v;
  if (v < 0) {
    *p++ = '-';
    u = -u;
  }
  char t[5];
  uint8_t n = 0;
  do {
    t[n++] = '0' + u % 10;
    u /= 10;
  } while (u);
  while (n) *p++ = t[--n];
  return p;
}

bool setupSensor() {
  if (readReg(0x00) != 0xE5) return false;  // 晶片編號
  writeReg(0x2D, 0x00);                     // 先停止
  writeReg(0x2C, RATE);                     // 取樣率
  writeReg(0x31, 0x0B);                     // 全解析度、±16 g（約 3.9 mg/格）
  writeReg(0x38, 0x00);                     // 清空 FIFO
  writeReg(0x38, 0x80);                     // FIFO 連續模式：序列埠忙的時候不會漏資料
  writeReg(0x2D, 0x08);                     // 開始量
  return true;
}

void setup() {
  pinMode(PIN_CS, OUTPUT);
  digitalWrite(PIN_CS, HIGH);
  Serial.begin(BAUD);
  SPI.begin();
  delay(20);
  while (!setupSensor()) {
    Serial.println(F("# 找不到 ADXL345，請檢查接線"));
    delay(1000);
  }
}

void loop() {
  uint8_t n = readReg(0x39) & 0x3F;  // FIFO 裡有幾筆
  if (n >= 32) lost++;               // 滿了，代表有漏
  while (n--) {
    uint8_t b[6];
    readRegs(0x32, b, 6);
    char line[24];
    char *p = put(line, (int16_t)(b[1] << 8 | b[0]));
    *p++ = ',';
    p = put(p, (int16_t)(b[3] << 8 | b[2]));
    *p++ = ',';
    p = put(p, (int16_t)(b[5] << 8 | b[4]));
    *p++ = '\n';
    Serial.write((const uint8_t *)line, p - line);
    if (sent++ % FS == 0) {
      Serial.print(F("# fs="));
      Serial.print(FS);
      Serial.print(F(" g=0.0039 lost="));
      Serial.println(lost);
    }
    delayMicroseconds(3);  // 兩次讀 FIFO 之間要隔 5 微秒以上（加上其他指令的時間）
  }
}
