#ifndef LZB_ESP32_ARDU_TFLITE_H
#define LZB_ESP32_ARDU_TFLITE_H

#include <Arduino.h>

class LzbEsp32ArduTFLite
{
private:
    static int16_t audioRingBuffer[];
    static int writePos;

public:
    static int16_t *ratiocinateBuf; // 识别数据缓存
    static int ratiocinateIndex;    // 识别数据下标
    static int ratiocinateBufSize;  // 识数组缓存大小

    unsigned static long ratiocinateLastTime; // 数组记录实际，超时没有声音就清除

    static float *featuresBuf;  // 特征缓存
    static int featuresIndex;   // 特征缓存下标
    static int featuresBufSize; // 特征缓存大小

    static int modelInputSize; // 模型单次需要输入特征数量

    static void pushAudioData(const int16_t *newSamples, int count);
    static bool detectWakeWord();

    static void extractFeatures(const int16_t *mic_buffer, int length, float *out_features);
    static bool init();
    static void writeBuf(int16_t *micBuf, int length);
    static bool ratiocinate(int16_t *micBuf, int length);
};

#endif