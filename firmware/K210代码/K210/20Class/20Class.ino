#include <Arduino.h>
#include <Sentry.h>

// 使用ESP32的硬件串口，无需软件串口
typedef Sentry2 Sentry;

//#define SENTRY_I2C
#define SENTRY_UART

#ifdef SENTRY_I2C
#include <Wire.h>
#endif

// ESP32有多个硬件UART，这里使用UART2
#ifdef SENTRY_UART
// ESP32的UART2引脚定义（可根据实际接线修改）
// 注意：ESP32的GPIO引脚功能可配置，这里选择常用的引脚组合
#define SENTRY_UART_NUM UART_NUM_2
#define TX_PIN 12  // GPIO12 作为 UART2 TX
#define RX_PIN 13  // GPIO13 作为 UART2 RX
#endif

// 定义视觉识别类型为20类物体识别
#define VISION_TYPE Sentry::kVision20Classes
Sentry sentry;

// 20类物体的名称数组，与识别结果标签对应
const char* classes20[] = {"unknown",
                           "Airplane",
                           "Bicycle",
                           "Bird",
                           "Boat",
                           "Bottle",
                           "Bus",
                           "Car",
                           "Cat",
                           "Chair",
                           "Cow",
                           "Dining Table",
                           "Dog",
                           "Horse",
                           "Motorbike",
                           "Person",
                           "Potted Plant",
                           "Sheep",
                           "Sofa",
                           "Train",
                           "TV Monitor"};

void setup() {
  sentry_err_t err = SENTRY_OK;

  // 初始化ESP32的硬件串口0（用于与电脑通信）
  Serial.begin(115200);  // ESP32通常使用更高的波特率

  Serial.println("等待Sentry传感器初始化...");
  
#ifdef SENTRY_I2C
  // 初始化I2C通信
  Wire.begin();
  // 等待Sentry通过I2C初始化成功
  while (SENTRY_OK != sentry.begin(&Wire)) { 
    delay(100);
    yield(); 
  }
#endif  // SENTRY_I2C

#ifdef SENTRY_UART
  // 初始化ESP32的UART2（用于与Sentry通信）
  Serial2.begin(9600, SERIAL_8N1, RX_PIN, TX_PIN);
  
  // 等待Sentry通过UART初始化成功
  while (SENTRY_OK != sentry.begin(&Serial2)) { 
    delay(100);
    yield(); 
  }
#endif  // SENTRY_UART

  Serial.println("Sentry传感器初始化成功.");
  
  // 启动视觉识别功能
  err = sentry.VisionBegin(VISION_TYPE);
  Serial.print("启动20类物体识别功能 ");
  
  if (err) {
    Serial.print("失败: 0x");
  } else {
    Serial.print("成功: 0x");
  }
  Serial.println(err, HEX);
}

void loop() {
  // 获取识别到的物体数量
  int obj_num = sentry.GetValue(VISION_TYPE, kStatus);
  
  // 如果识别到物体
  if (obj_num) {
    Serial.print("共识别到 ");
    Serial.print(obj_num);
    Serial.println(" 个物体");
    
    // 逐个输出物体信息
    for (int i = 1; i <= obj_num; ++i) {
      int x = sentry.GetValue(VISION_TYPE, kXValue, i);      // 中心点X坐标
      int y = sentry.GetValue(VISION_TYPE, kYValue, i);      // 中心点Y坐标
      int w = sentry.GetValue(VISION_TYPE, kWidthValue, i);  // 宽度
      int h = sentry.GetValue(VISION_TYPE, kHeightValue, i); // 高度
      int l = sentry.GetValue(VISION_TYPE, kLabel, i);       // 物体标签
      
      Serial.print("  物体");
      Serial.print(i);
      Serial.print(": ");
      Serial.print("x=");
      Serial.print(x);
      Serial.print(", y=");
      Serial.print(y);
      Serial.print(", 宽度=");
      Serial.print(w);
      Serial.print(", 高度=");
      Serial.print(h);
      Serial.print(", 类别=");
      // 确保标签索引在有效范围内
      if (l >= 0 && l < 21) {
        Serial.println(classes20[l]);
      } else {
        Serial.println("未知类别");
      }
    }
  }
  
  delay(100);  // 适当延时，降低CPU占用
}
