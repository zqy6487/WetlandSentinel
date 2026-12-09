#include <HardwareSerial.h>

// 定义 UART2 的 RX/TX 引脚（根据开发板实际连接修改）
#define RX2_PIN 13  // GPIO13 作为 UART2 接收引脚
#define TX2_PIN 12  // GPIO12 作为 UART2 发送引脚

void setup() {
  Serial.begin(9600);       // 电脑串口（用于调试）

  // 初始化 UART2（硬件串口，波特率 9600，数据位 8，停止位 1，无校验）
  Serial2.begin(9600, SERIAL_8N1, RX2_PIN, TX2_PIN);
  Serial.println("UART2 初始化完成");

  // LoRa M0/M1 置低：正常透传模式 (Mode 0)
  pinMode(2, OUTPUT);
  digitalWrite(2, LOW);
  pinMode(4, OUTPUT);
  digitalWrite(4, LOW);

  
  delay(100);
  
}

void loop() {
  String sendData = "Hello from LoRa! " ;
  // 通过 LoRa 模块发送数据
  Serial2.println(sendData); 
  delay(1000);  // 每隔1秒发送一次
}