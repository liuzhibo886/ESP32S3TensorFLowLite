#ifndef LZB_ESP32_NS4168_IMP441_H
#define LZB_ESP32_NS4168_IMP441_H

#include <Arduino.h>
#include <Audio.h> // 包含 Audio 库头文件

class LzbNS4168IMP441
{
private:
    // 私有成员变量（全部设为静态）
    static int I2S_BCLK_PIN;                               // 位时钟 (BCLK)
    static int I2S_LRCK_PIN;                               // 左右声道时钟 (LRCK/WSEL)
    static int I2S_DOUT_PIN;                               // 数据输出 (DIN)
    static int I2S_DIN_PIN;                                // 数据输入 (DIN)
    static Audio audio;                                    // 音频播放对象
    static int16_t nlms_process(int16_t mic, int16_t ref); // 回音消除
    static void initI2S();                                 // 初始化 麦克风
    static void loopRead();                                //   循环读取麦克风数据
    static int16_t mic_buffer[1024];                       // 音频缓存
    static int16_t ref_buffer[1024];                       // 参考音频缓存


public:
    // 公共接口函数（全部设为静态方法）
    static void init(int bclk, int lrck, int dout, int din); // 初始化函数
    static void loop();                                      // 主循环函数
};

#endif
