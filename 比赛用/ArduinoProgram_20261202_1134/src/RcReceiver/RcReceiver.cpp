#include "RcReceiver.h"

// 构造函数：仅初始化接收器地址
RcReceiver::RcReceiver(int address) {
  _receiverAddress = address;
}

// 核心初始化方法：整合原setup中所有初始化逻辑
void RcReceiver::init(int baudRate) {
  // 1. 初始化串口（原Serial.begin）
  Serial.begin(baudRate);
  while (!Serial); // 等待串口就绪（兼容部分板型）

  // 2. 所有变量清零（原setup中的变量初始化）
  butA = 0;
  butB = 0;
  butC = 0;
  butD = 0;
  joy1X = 0;
  joy1Y = 0;
  joy2X = 0;
  joy2Y = 0;
  zygsx = 0;
  zygzy = 0;
  yygsx = 0;
  yygzy = 0;
  skbh = 0;

  // 3. 初始化I2C（原Wire.begin）
  Wire.begin();

  // 4. 原RcReceiverInit()逻辑（空方法，保留扩展性）
  // 可在此添加后续需要的初始化逻辑
}

// 私有方法：获取指定位的值
int RcReceiver::getBit(int value, int position) {
  uint8_t mask = (1 << position);
  return ((value & mask) ? 1 : 0);
}

// 私有方法：摇杆数据解析
int RcReceiver::rockerDataAnalysis(int dir, int val) {
  int data = 0;
  if (dir == 0) {
    data = val;
  } else {
    data = -val; // 修复原代码逻辑错误
  }
  return data;
}

// 读取并解析数据
void RcReceiver::readData() {
  uint8_t i = 0;
  Wire.requestFrom(_receiverAddress, 5); // 读取5字节I2C数据
  
  // 读取数据到缓冲区
  while (Wire.available() && i < 5) {
    _dataBuffer[i] = Wire.read();
    i++;
  }

  // 解析数据（修复原代码数组索引错误）
  butA = getBit(_dataBuffer[0], 0);
  butB = getBit(_dataBuffer[0], 1);
  butC = getBit(_dataBuffer[0], 2);
  butD = getBit(_dataBuffer[0], 3);
  joy1X = rockerDataAnalysis(getBit(_dataBuffer[0], 4), _dataBuffer[1]);
  joy1Y = rockerDataAnalysis(getBit(_dataBuffer[0], 5), _dataBuffer[2]);
  joy2X = rockerDataAnalysis(getBit(_dataBuffer[0], 6), _dataBuffer[3]);
  joy2Y = rockerDataAnalysis(getBit(_dataBuffer[0], 7), _dataBuffer[4]);
}