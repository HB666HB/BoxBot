#ifndef RC_RECEIVER_H
#define RC_RECEIVER_H

#include <Arduino.h>
#include <Wire.h>

class RcReceiver {
  private:
    // 私有成员
    int _receiverAddress;
    uint8_t _dataBuffer[6];
    
    // 私有工具方法
    int getBit(int value, int position);
    int rockerDataAnalysis(int dir, int val);

  public:
    // 可外部访问的传感器数据
    uint8_t butA;
    uint8_t butB;
    uint8_t butC;
    uint8_t butD;
    int joy1X;
    int joy1Y;
    int joy2X;
    int joy2Y;
    int zygsx;
    int zygzy;
    int yygsx;
    int yygzy;
    int skbh;

    // 引脚配置（默认值与原代码一致，可外部修改）
    int pwmPinA = 3;    int digitalPinA = 2;
    int pwmPinB = 5;    int digitalPinB = 4;
    int pwmPinC = 6;    int digitalPinC = 7;
    int pwmPinD = 9;    int digitalPinD = 8;
    int pwmPinE = 10;   int digitalPinE = A0;
    int pwmPinF = 11;   int digitalPinF = A1;
    int pwmPinG = 12;   int digitalPinG = A2;
    int pwmPinH = 13;   int digitalPinH = A3;

    // 构造函数（仅指定地址）
    RcReceiver(int address = 4);
    
    // 核心方法：一键完成所有初始化（替代原setup中的所有初始化逻辑）
    void init(int baudRate = 9600);
    
    // 读取数据方法
    void readData();
};

extern RcReceiver rcReceiver;

#endif