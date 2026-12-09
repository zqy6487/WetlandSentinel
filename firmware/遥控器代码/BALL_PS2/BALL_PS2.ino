/*
 * WetlandSentinel 手持LoRa遥控器固件（修正版）
 * 硬件：ESP32 + 双摇杆 + SSD1306 OLED + SX1278 LoRa (UART2)
 *
 * 修复内容：
 *   1. 修复摇杆2锁定判断逻辑：原代码判断 stableCmd.startsWith("Joy2")，但 stableCmd 存的是
 *      命令字符而非 "Joy2" 文本，导致条件恒为 false；现改为显式记录 activeJoy (0/1/2)。
 *   2. 为摇杆2按键补全消抖逻辑（原代码仅对摇杆1按键消抖）。
 *   3. 统一摇杆2发送命令与主控固件一致（原代码发送 x/A/z 主控无法识别）：
 *      Joy2 上 -> stepid=on（开启步进PID）
 *      Joy2 下 -> stepid=off（关闭步进PID）
 *      Joy2 左 -> -（减速）
 *      Joy2 右 -> +（加速）
 *      Joy2 按下 -> calibrate（校准传感器）
 */
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <HardwareSerial.h>

// OLED屏幕参数
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_SDA 21
#define OLED_SCL 22

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// LoRa模块UART2引脚
#define RX2_PIN 16
#define TX2_PIN 17
#define LORA_M0_PIN 2
#define LORA_M1_PIN 4

// 摇杆1引脚定义
#define JOY1_X_PIN 34
#define JOY1_Y_PIN 35
#define JOY1_SW_PIN 26

// 摇杆2引脚定义
#define JOY2_X_PIN 32
#define JOY2_Y_PIN 33
#define JOY2_SW_PIN 25

// 方向判断阈值
#define THRESHOLD 600
#define DEBOUNCE_DELAY 20
#define STABLE_DELAY 30

struct DebouncedButton {
  bool lastRaw = HIGH;
  bool stable = HIGH;
  unsigned long lastChange = 0;

  bool update(bool raw, unsigned long now) {
    if (raw != lastRaw) {
      lastChange = now;
      lastRaw = raw;
    }
    if (now - lastChange >= DEBOUNCE_DELAY) {
      stable = raw;
    }
    return stable;
  }
};

DebouncedButton joy1Btn, joy2Btn;

unsigned long lastStateChange = 0;
String stableCmd = "";
String lastCmd = "";
int activeJoy = 0;  // 0: 空闲, 1: 摇杆1, 2: 摇杆2

void updateDisplay(const String& action, const String& cmd);

void setup() {
  Serial.begin(115200);
  Serial2.begin(9600, SERIAL_8N1, RX2_PIN, TX2_PIN);
  Serial.println("LoRa UART2 initialized");

  // LoRa M0/M1 置低：正常透传模式
  pinMode(LORA_M0_PIN, OUTPUT);
  digitalWrite(LORA_M0_PIN, LOW);
  pinMode(LORA_M1_PIN, OUTPUT);
  digitalWrite(LORA_M1_PIN, LOW);

  pinMode(JOY1_SW_PIN, INPUT_PULLUP);
  pinMode(JOY2_SW_PIN, INPUT_PULLUP);

  Wire.begin(OLED_SDA, OLED_SCL);
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println(F("SSD1306 init failed"));
    for (;;) delay(100);
  }

  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println("WetlandSentinel");
  display.setCursor(0, 16);
  display.println("System Ready");
  display.display();

  delay(100);
}

void loop() {
  unsigned long currentTime = millis();

  // 读取摇杆1与按键（带消抖）
  int joy1X = analogRead(JOY1_X_PIN);
  int joy1Y = analogRead(JOY1_Y_PIN);
  bool joy1Sw = joy1Btn.update(digitalRead(JOY1_SW_PIN), currentTime);

  // 读取摇杆2与按键（带消抖）
  int joy2X = analogRead(JOY2_X_PIN);
  int joy2Y = analogRead(JOY2_Y_PIN);
  bool joy2Sw = joy2Btn.update(digitalRead(JOY2_SW_PIN), currentTime);

  String currentCmd = "";
  String actionText = "";
  int cmdJoy = 0;

  // 若摇杆2正在操作，优先读取摇杆2
  auto readJoy2 = [&]() {
    if (joy2Y < 2048 - THRESHOLD) {
      currentCmd = "stepid=on";
      actionText = "Joy2: StepPID ON";
      cmdJoy = 2;
    } else if (joy2Y > 2048 + THRESHOLD) {
      currentCmd = "stepid=off";
      actionText = "Joy2: StepPID OFF";
      cmdJoy = 2;
    } else if (joy2X < 2048 - THRESHOLD) {
      currentCmd = "-";
      actionText = "Joy2: Speed Down (-)";
      cmdJoy = 2;
    } else if (joy2X > 2048 + THRESHOLD) {
      currentCmd = "+";
      actionText = "Joy2: Speed Up (+)";
      cmdJoy = 2;
    } else if (joy2Sw == LOW) {
      currentCmd = "calibrate";
      actionText = "Joy2: Calibrate";
      cmdJoy = 2;
    }
  };

  auto readJoy1 = [&]() {
    if (joy1Y < 2048 - THRESHOLD) {
      currentCmd = "l";
      actionText = "Joy1: Roll Left (l)";
      cmdJoy = 1;
    } else if (joy1Y > 2048 + THRESHOLD) {
      currentCmd = "r";
      actionText = "Joy1: Roll Right (r)";
      cmdJoy = 1;
    } else if (joy1X < 2048 - THRESHOLD) {
      currentCmd = "b";
      actionText = "Joy1: Backward (b)";
      cmdJoy = 1;
    } else if (joy1X > 2048 + THRESHOLD) {
      currentCmd = "f";
      actionText = "Joy1: Forward (f)";
      cmdJoy = 1;
    } else if (joy1Sw == LOW) {
      currentCmd = "s";
      actionText = "Joy1: Stop/Zero (s)";
      cmdJoy = 1;
    }
  };

  if (activeJoy == 2) {
    readJoy2();
    if (currentCmd.isEmpty()) readJoy1();
  } else {
    readJoy1();
    if (currentCmd.isEmpty()) readJoy2();
  }

  // 状态稳定性处理（去抖防闪烁）
  if (currentCmd != stableCmd) {
    if (lastStateChange == 0) {
      lastStateChange = currentTime;
    } else if (currentTime - lastStateChange >= STABLE_DELAY) {
      stableCmd = currentCmd;
      activeJoy = cmdJoy;
      lastStateChange = 0;

      if (!currentCmd.isEmpty() && currentCmd != lastCmd) {
        Serial2.println(currentCmd);
        Serial.print("LoRa sent: ");
        Serial.print(currentCmd);
        Serial.print(" - ");
        Serial.println(actionText);
        updateDisplay(actionText, currentCmd);
        lastCmd = currentCmd;
      } else if (currentCmd.isEmpty() && !lastCmd.isEmpty()) {
        lastCmd = "";
        updateDisplay("Standby", "LoRa Ready");
      }
    }
  } else {
    lastStateChange = 0;
  }

  delay(30);
}

void updateDisplay(const String& action, const String& cmd) {
  display.clearDisplay();
  display.setCursor(0, 0);
  display.println("Action:");
  display.setCursor(0, 16);
  display.println(action);
  display.setCursor(0, 32);
  display.print("Sent: ");
  display.println(cmd);
  display.display();
}
