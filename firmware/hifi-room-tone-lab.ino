/*
 * hifi-room-tone-lab.ino
 * Hi-Fi 房間音色實驗室 — ESP32 量測韌體 (MIT)
 * 功能: I2S MEMS 麥克風(INMP441) 量測 SPL/RMS 與低頻能量,
 *       依房間尺寸計算軸向房間模式, 序列埠/MQTT 回報, LED 峰值指示
 * 模式公式: f = c/2 * sqrt((nx/L)^2+(ny/W)^2+(nz/H)^2), c=343 m/s
 * 指令: room=4.5,3.6,2.7 設定長寬高(m), modes 列出 200Hz 以下模式
 * 注意: 未校正麥克風僅供相對比較; 絕對 SPL 需以校正器/參考聲壓計校正。
 *       測試音量勿長時間超過 85 dBA, 保護聽力與喇叭。
 */
#include <WiFi.h>
#include <PubSubClient.h>
#include <driver/i2s.h>
#include <math.h>

const char* WIFI_SSID = "YOUR_SSID";
const char* WIFI_PASS = "YOUR_PASSWORD";
const char* MQTT_HOST = "192.168.1.10";
#define I2S_WS 25
#define I2S_SCK 26
#define I2S_SD 22
#define PIN_LED 27
const int SAMPLE_RATE = 16000;
const float SPL_OFFSET_DB = 94.0; // 以 94dB 校正器對照後調整
float roomL = 4.5, roomW = 3.6, roomH = 2.7;
WiFiClient net; PubSubClient mqtt(net);

void i2sInit() {
  i2s_config_t cfg = {};
  cfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX);
  cfg.sample_rate = SAMPLE_RATE;
  cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT;
  cfg.channel_format = I2S_CHANNEL_FMT_ONLY_LEFT;
  cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  cfg.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  cfg.dma_buf_count = 8; cfg.dma_buf_len = 512;
  i2s_driver_install(I2S_NUM_0, &cfg, 0, NULL);
  i2s_pin_config_t pins = {I2S_SCK, I2S_WS, I2S_PIN_NO_CHANGE, I2S_SD};
  i2s_set_pin(I2S_NUM_0, &pins);
}
void printModes() {
  Serial.println("Axial/tangential modes < 200 Hz:");
  for (int nx=0; nx<=3; nx++) for (int ny=0; ny<=3; ny++) for (int nz=0; nz<=2; nz++) {
    if (!nx && !ny && !nz) continue;
    float f = 171.5 * sqrt(pow(nx/roomL,2) + pow(ny/roomW,2) + pow(nz/roomH,2));
    if (f < 200) Serial.printf("(%d,%d,%d) %.1f Hz\n", nx, ny, nz, f);
  }
}
void handleCmd(String s) {
  s.trim();
  if (s.startsWith("room=")) {
    int a=s.indexOf(','), b=s.indexOf(',', a+1);
    roomL=s.substring(5,a).toFloat(); roomW=s.substring(a+1,b).toFloat();
    roomH=s.substring(b+1).toFloat(); printModes();
  } else if (s=="modes") printModes();
}
void setup() {
  Serial.begin(115200); pinMode(PIN_LED, OUTPUT);
  i2sInit();
  WiFi.mode(WIFI_STA); WiFi.begin(WIFI_SSID, WIFI_PASS);
  mqtt.setServer(MQTT_HOST, 1883);
  printModes();
}
void loop() {
  if (WiFi.status()==WL_CONNECTED && !mqtt.connected()) mqtt.connect("hifi-room");
  mqtt.loop();
  if (Serial.available()) handleCmd(Serial.readStringUntil('\n'));
  static int32_t buf[512]; size_t bytesRead = 0;
  i2s_read(I2S_NUM_0, buf, sizeof(buf), &bytesRead, portMAX_DELAY);
  int n = bytesRead / sizeof(int32_t); if (!n) return;
  double sumSq = 0; int32_t peak = 0;
  for (int i=0;i<n;i++) {
    int32_t v = buf[i] >> 8; // INMP441 24-bit in 32-bit frame
    sumSq += (double)v * v;
    if (abs(v) > peak) peak = abs(v);
  }
  double rms = sqrt(sumSq / n) / 8388608.0; // 正規化 0-1
  float dbfs = 20 * log10(rms + 1e-9);
  float spl = dbfs + SPL_OFFSET_DB;
  digitalWrite(PIN_LED, spl > 85 ? HIGH : LOW);
  static unsigned long last=0;
  if (millis()-last > 1000) {
    last = millis();
    char msg[128];
    snprintf(msg, sizeof(msg), "{\"spl_db\":%.1f,\"dbfs\":%.1f,\"peak\":%ld}", spl, dbfs, (long)peak);
    Serial.println(msg);
    if (mqtt.connected()) mqtt.publish("hifi/room", msg);
  }
}
