/*
 * PH与浑浊度传感器数据采集及LoRa传输系统（修正版）
 * 功能：同时读取PH值（SEN0161）和浑浊度（TS-300B）数据，每5秒通过LoRa模块发送一次。
 *
 * 修复内容：
 *   1. 修复引脚冲突：原代码将 LED 与 LoRa M0 同时绑定到 GPIO13，每 800 ms 翻转 LED
 *      会反复切换 LoRa 模块工作模式（Mode 0 <-> Mode 1）；现将 LED 移至 ESP32 板载 GPIO2。
 *   2. 修复启动期均值失真：原代码在前 40 次采样未满时仍按 40 点求平均，导致上电初期读数偏低；
 *      现按实际有效样本数 pHSampleCount 计算均值，凑满 40 点后执行去极值（38 点）平均。
 *   3. 修复 avergearray() 在 number < 5 时的整数除法截断问题。
 */

#include <HardwareSerial.h>

// PH传感器相关定义
#define SensorPin 34           // GPIO34：PH传感器模拟输入（ADC1_CH6）
#define Offset 10.454f         // PH偏差补偿值（需根据标准缓冲液实际校准）
#define LED_PIN 2              // ESP32 板载LED指示灯（避免与 LoRa M0 引脚 GPIO13 冲突）
#define samplingInterval 20    // PH采样间隔(ms)
#define printInterval 800      // 串口打印间隔(ms)
#define ArrayLenth 40          // PH滑动窗口长度（论文 Sec. III-D：40 点去极值留 38 点）

int pHArray[ArrayLenth];
int pHArrayIndex = 0;
int pHSampleCount = 0;

// 浑浊度传感器相关定义
#define TUSensorPin 35         // GPIO35：浑浊度传感器模拟输入（ADC1_CH7）
float TU = 0.0f;               // 浑浊度原始电压值 (V)
float TU_value = 0.0f;         // 计算后的浑浊度值 (NTU)
float TU_calibration = 0.0f;   // 温度补偿后的浑浊度电压 (V)
float temp_data = 25.0f;       // 水温 (℃，默认 25℃，可外接温度传感器更新)
float K_Value = 3347.19f;      // 浑浊度校准系数

// LoRa模块相关定义（UART2）
#define RX2_PIN 16             // UART2接收引脚（连接LoRa模块TX）
#define TX2_PIN 17             // UART2发送引脚（连接LoRa模块RX）
#define LORA_M0_PIN 13         // LoRa M0引脚（低电平：正常透传模式 Mode 0）
#define LORA_M1_PIN 15         // LoRa M1引脚（低电平：正常透传模式 Mode 0）
#define LORA_SEND_INTERVAL 5000  // LoRa发送间隔(ms)

HardwareSerial LoRaSerial(2);

double avergearray(int* arr, int number);

void setup(void) {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  Serial.begin(115200);
  Serial.println("PH & Turbidity Sensor with LoRa Transmission");

  // 初始化LoRa模块通信串口
  LoRaSerial.begin(9600, SERIAL_8N1, RX2_PIN, TX2_PIN);
  Serial.println("LoRa UART initialized");

  // 配置LoRa模块的M0、M1引脚为正常透传模式（M0=0, M1=0）
  pinMode(LORA_M0_PIN, OUTPUT);
  digitalWrite(LORA_M0_PIN, LOW);
  pinMode(LORA_M1_PIN, OUTPUT);
  digitalWrite(LORA_M1_PIN, LOW);

  delay(100);
}

void loop(void) {
  static unsigned long samplingTime = 0;
  static unsigned long printTime = 0;
  static unsigned long loraSendTime = 0;
  static float pHValue = 7.0f;
  static float voltage = 0.0f;

  unsigned long now = millis();

  // 定期采样PH值与浑浊度
  if (now - samplingTime >= samplingInterval) {
    samplingTime = now;

    // 读取PH传感器值并写入滑动窗口
    pHArray[pHArrayIndex] = analogRead(SensorPin);
    pHArrayIndex = (pHArrayIndex + 1) % ArrayLenth;
    if (pHSampleCount < ArrayLenth) {
      pHSampleCount++;
    }

    // 计算PH传感器平均电压值（去最大/最小值）
    voltage = (float)(avergearray(pHArray, pHSampleCount) * 3.3 / 4095.0);

    // 线性标定计算PH值并限幅到 [0, 14]
    pHValue = -5.7541f * voltage + Offset;
    if (pHValue < 0.0f) pHValue = 0.0f;
    if (pHValue > 14.0f) pHValue = 14.0f;

    // 读取浑浊度传感器值
    int tuSensorValue = analogRead(TUSensorPin);
    TU = tuSensorValue * (3.3f / 4095.0f);

    // 浑浊度温度补偿与标定
    TU_calibration = -0.0192f * (temp_data - 25.0f) + TU;
    TU_value = -865.68f * TU_calibration + K_Value;
    if (TU_value < 0.0f) TU_value = 0.0f;
    if (TU_value > 3000.0f) TU_value = 3000.0f;
  }

  // 定期通过串口打印数据
  if (now - printTime >= printInterval) {
    printTime = now;
    Serial.print("Voltage: ");
    Serial.print(voltage, 2);
    Serial.print("V    pH value: ");
    Serial.print(pHValue, 2);
    Serial.print("    TU Value: ");
    Serial.print(TU_value, 1);
    Serial.println("NTU");

    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
  }

  // 每5秒通过LoRa发送一次整合数据
  if (now - loraSendTime >= LORA_SEND_INTERVAL) {
    loraSendTime = now;
    String loraData = "pH:";
    loraData += String(pHValue, 2);
    loraData += ",Voltage:";
    loraData += String(voltage, 2);
    loraData += "V,TU:";
    loraData += String(TU_value, 1);
    loraData += "NTU";

    LoRaSerial.println(loraData);
    Serial.print("Sent via LoRa: ");
    Serial.println(loraData);
  }
}

// 数组平均值计算函数（number >= 5 时去除 1 个最大值和 1 个最小值以抑制野值）
double avergearray(int* arr, int number) {
  if (number <= 0) {
    Serial.println("Error: Invalid array length for averaging!");
    return 0.0;
  }

  if (number < 5) {
    long amount = 0;
    for (int i = 0; i < number; i++) {
      amount += arr[i];
    }
    return (double)amount / (double)number;
  }

  int minVal = arr[0];
  int maxVal = arr[1];
  if (minVal > maxVal) {
    int tmp = minVal;
    minVal = maxVal;
    maxVal = tmp;
  }

  long amount = 0;
  for (int i = 2; i < number; i++) {
    if (arr[i] < minVal) {
      amount += minVal;
      minVal = arr[i];
    } else if (arr[i] > maxVal) {
      amount += maxVal;
      maxVal = arr[i];
    } else {
      amount += arr[i];
    }
  }

  return (double)amount / (double)(number - 2);
}
