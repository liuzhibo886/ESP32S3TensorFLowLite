#include "LzbEsp32ArduTFLiteWrapper.h"
#include "LzbEsp32ArduTFLite.h"
#include "model01.h"
#include <ArduinoLog.h>
#include <arduinoFFT.h>

// ========== 参数定义 ==========
#define SAMPLE_RATE 16000      // 音频采样率：16kHz
#define FRAME_LEN 256          // 每帧样本数：16ms 窗长
#define HOP_LEN 80             // 帧移步长：5ms，68.75% 重叠
#define INPUT_SIZE 16          // MFCC 特征维度：16 维
#define NUM_FFT 512            // FFT 点数：512 (2 的幂，兼容 arduinoFFT)
#define TIME_STEPS 32          // 时间步数：32 帧 × 5ms = 160ms 上下文
                               // 模型输入形状：[32, 16] = 512 个特征

constexpr int kTensorArenaSize = 1024 * 100; // 实际大小根据模型需求调整
// alignas(16) uint8_t tensorArena[kTensorArenaSize];

uint8_t *tensorArena = nullptr; // 使用指针，在堆上分配

// ========== 全局变量 ==========
ArduinoFFT<double> FFT; // 终极正确写法，不再报错

// PSRAM 缓冲区（如有需要可换为 DRAM）
float *fft_input_psram = nullptr;
float *power_spectrum_psram = nullptr;
float *mfcc_features_psram = nullptr;

// 局部缓冲区
static float fft_input_local[FRAME_LEN];
static float hamming[NUM_FFT];

// 音频数据缓存
// 跟采样率，单双声道相关，修改配置的时候记得同步修改这个值,1ms 16个样本 个样本
int LzbEsp32ArduTFLite::ratiocinateBufSize = 256;
int LzbEsp32ArduTFLite::ratiocinateIndex = 0;
int16_t *LzbEsp32ArduTFLite::ratiocinateBuf = nullptr;     // PSRAM 中分配的音频数据缓存
unsigned long LzbEsp32ArduTFLite::ratiocinateLastTime = 0; // ratiocinateLastTime

// 识别特征缓存
float *LzbEsp32ArduTFLite::featuresBuf = nullptr;         // 特征缓存
int LzbEsp32ArduTFLite::featuresIndex = 0;                // 特征缓存下标
int LzbEsp32ArduTFLite::featuresBufSize = INPUT_SIZE * 2; // 20 ms 一次 40 个 缓存2秒的

int LzbEsp32ArduTFLite::modelInputSize = 256; // 模型单次需要输入特征数量

// ========== 初始化函数 ==========

void init_hamming()
{
    for (int i = 0; i < NUM_FFT; i++)
    {
        hamming[i] = 0.54f - 0.46f * cosf(2.0f * PI * i / (NUM_FFT - 1));
    }
}

void init_psram_buffers()
{
    fft_input_psram = (float *)ps_malloc(NUM_FFT * sizeof(float));
    power_spectrum_psram = (float *)ps_malloc((NUM_FFT / 2) * sizeof(float));
    mfcc_features_psram = (float *)ps_malloc(INPUT_SIZE * sizeof(float));

    if (!fft_input_psram || !power_spectrum_psram || !mfcc_features_psram)
    {
        Serial.println("PSRAM allocation failed!");
        while (1)
            ;
    }
}

void init_fft_plan()
{
    // ArduinoFFT 无句柄，无需初始化
}

// ========== 特征提取（核心逻辑，已用 ArduinoFFT 实现）==========
void LzbEsp32ArduTFLite::extractFeatures(const int16_t *mic_buffer, int length, float *out_features)
{
    int16_t frame[FRAME_LEN];
    int copy_len = (length < FRAME_LEN) ? length : FRAME_LEN;
    for (int i = 0; i < copy_len; i++)
    {
        frame[i] = mic_buffer[i];
    }
    for (int i = copy_len; i < FRAME_LEN; i++)
    {
        frame[i] = 0;
    }

    for (int i = 0; i < FRAME_LEN; i++)
    {
        fft_input_psram[i] = frame[i] / 32768.0f * hamming[i];
    }

    double vReal[FRAME_LEN];
    double vImag[FRAME_LEN];

    for (int i = 0; i < FRAME_LEN; i++)
    {
        vReal[i] = fft_input_psram[i];
        vImag[i] = 0.0;
    }

    FFT.windowing(vReal, FRAME_LEN, FFT_WIN_TYP_HAMMING, FFT_FORWARD);
    FFT.compute(vReal, vImag, FRAME_LEN, FFT_FORWARD);
    FFT.complexToMagnitude(vReal, vImag, FRAME_LEN);

    for (int i = 0; i < NUM_FFT / 2; i++)
    {
        power_spectrum_psram[i] = vReal[i] * vReal[i];
    }

    constexpr float MEL_MIN_HZ = 0.0f;
    constexpr float MEL_MAX_HZ = 8000.0f;
    float mel_energies[INPUT_SIZE];

    for (int m = 0; m < INPUT_SIZE; m++)
    {
        float hz_start = MEL_MIN_HZ + (m * (MEL_MAX_HZ - MEL_MIN_HZ)) / INPUT_SIZE;
        float hz_end = MEL_MIN_HZ + ((m + 1) * (MEL_MAX_HZ - MEL_MIN_HZ)) / INPUT_SIZE;

        int bin_start = (int)(hz_start * NUM_FFT / SAMPLE_RATE);
        int bin_end = (int)(hz_end * NUM_FFT / SAMPLE_RATE);

        if (bin_start < 0)
            bin_start = 0;
        if (bin_end > NUM_FFT / 2)
            bin_end = NUM_FFT / 2;
        if (bin_end <= bin_start)
            bin_end = bin_start + 1;

        float sum = 0.0f;
        int count = 0;
        for (int k = bin_start; k < bin_end; k++)
        {
            if (k < NUM_FFT / 2 && vReal[k] > 0)
            {
                sum += logf(vReal[k] + 1e-6f);
                count++;
            }
        }

        if (count > 0)
            sum /= count;
        mel_energies[m] = sum;
    }

    for (int n = 0; n < INPUT_SIZE; n++)
    {
        float dct_sum = 0.0f;
        for (int m = 0; m < INPUT_SIZE; m++)
        {
            float angle = PI * n * (m + 0.5f) / INPUT_SIZE;
            dct_sum += mel_energies[m] * cosf(angle);
        }

        if (n == 0)
        {
            dct_sum /= sqrtf(INPUT_SIZE);
        }
        else
        {
            dct_sum *= sqrtf(2.0f / INPUT_SIZE);
        }

        out_features[n] = dct_sum;
    }

    float mean = 0.0f;
    float variance = 0.0f;
    for (int i = 0; i < INPUT_SIZE; i++)
    {
        mean += out_features[i];
    }
    mean /= INPUT_SIZE;

    for (int i = 0; i < INPUT_SIZE; i++)
    {
        float diff = out_features[i] - mean;
        variance += diff * diff;
    }
    variance = sqrtf(variance / INPUT_SIZE);

    if (variance > 1e-6f)
    {
        for (int i = 0; i < INPUT_SIZE; i++)
        {
            out_features[i] = (out_features[i] - mean) / variance;
        }
    }
}

// ========== 模型初始化 ==========
bool LzbEsp32ArduTFLite::init()
{
    tensorArena = (uint8_t *)ps_malloc(kTensorArenaSize);
    if (tensorArena == nullptr)
    {
        Serial.println("ps_malloc 分配 tensorArena 失败！");
        return false;
    }

    ratiocinateBuf = (int16_t *)ps_malloc(ratiocinateBufSize * sizeof(int16_t));
    featuresBuf = (float *)ps_malloc(featuresBufSize * sizeof(float));

    Serial.printf("成功在堆上分配 %u 字节的 tensorArena\n", kTensorArenaSize);

    init_hamming();
    init_psram_buffers();
    init_fft_plan();

    if (!modelInit(g_model01, tensorArena, kTensorArenaSize))
    {
        Serial.println("模型初始化失败");
        return false;
    }
    Serial.println("模型初始化成功");
    return true;
}

/**
 *  检查信号幅度
 */
bool hasValidAudio(int16_t *micBuf, int length, int threshold = 100)
{
    int32_t sum = 0;
    for (int i = 0; i < length; i++)
    {
        sum += abs(micBuf[i]);
    }
    int average = sum / length;
    return average > threshold;
}
/**
 * 检查过零率
 */
bool hasValidZeroCrossing(int16_t *micBuf, int length, int minCrossings = 10)
{
    int crossings = 0;
    for (int i = 1; i < length; i++)
    {
        if ((micBuf[i - 1] >= 0 && micBuf[i] < 0) ||
            (micBuf[i - 1] < 0 && micBuf[i] >= 0))
        {
            crossings++;
        }
    }
    return crossings > minCrossings;
}

bool isValidAudioSignal(int16_t *micBuf, int length)
{
    bool hasFlag = false;
    if (length == 0 || micBuf == nullptr)
    {
        return hasFlag;
    }
    // 1. 检查是否有非零数据
    hasFlag = hasValidAudio(micBuf, length);
    if (!hasFlag)
    {
        return hasFlag;
    }
    hasFlag = hasValidZeroCrossing(micBuf, length);

    return hasFlag;
}

// ========== 推理入口（TODO：补充 modelSetInput / modelRun 等）==========
bool LzbEsp32ArduTFLite::ratiocinate(int16_t *micBuf, int length)
{
    float features[INPUT_SIZE];
    extractFeatures(micBuf, length, features);

    // 1. 将 40 维特征逐个写入模型输入张量
    for (int i = 0; i < INPUT_SIZE; i++)
    {
        float fe = features[i];
        int idx = featuresIndex % featuresBufSize;
        featuresBuf[idx] = fe;
        featuresIndex++;
    }

    if (featuresIndex >= modelInputSize)
    {
        int featuresIndexStart = featuresIndex - modelInputSize;
        for (int i = 0; i < modelInputSize; i++)
        {
            int idx = featuresIndexStart % featuresBufSize;
            float fe = featuresBuf[idx];
            featuresIndexStart++;
            if (!modelSetInput(fe, i))
            {
                Serial.println("设置模型输入失败，索引: " + String(i) + ", 特征值: " + String(fe));
                break;
            }
        }
    }
    else
    {
        return false;
    }

    // // 2. 执行推理
    if (!modelRunInference())
    {
        Serial.println("模型推理失败");
        return false;
    }

    // Serial.println("特征已成功写入模型输入张量");

    // // 2. TODO：运行推理（你需要自己实现 modelRunInference()）
    // // 假设你已经调用了推理，现在可以获取输出
    // 输出 [0]：噪声/背景音的概率
    // 输出 [1]：唤醒词的概率
    // 模型不一样，输出的节点数可能不同，具体要看节点
    // const int OUTPUT_SIZE = 2; // 请根据你的模型实际输出节点数修改，比如 1、3、5、10...
    float val0 = modelGetOutput(0); // 第 0 个输出值
    float val1 = modelGetOutput(1); // 第 0 个输出值

    Serial.printf("噪声背景音概率: %.4f, 唤醒词概率: %.4f \n", val0, val1);
    // Serial.printf("噪声背景音概率: %.4f \n", val0);
    return false;
}

void LzbEsp32ArduTFLite::writeBuf(int16_t *micBuf, int length)
{
    if (length < 1)
    {
        return;
    }

    bool flag = isValidAudioSignal(micBuf, length); // 先检查信号有效性，避免无效数据导致特征提取和推理异常
    if (!flag)
    {
        return;
    }

    // 超过3秒，就丢掉前面的数据
    if ((unsigned long)(millis() - ratiocinateLastTime) > 2000)
    {
        ratiocinateIndex = 0;
        featuresIndex = 0;
        Serial.printf("重置唤醒词数据：%d;%d \n", String(millis()).c_str(), String(ratiocinateLastTime).c_str());
    }

    ratiocinateLastTime = millis();

    for (int i = 0; i < length; i++)
    {
        //  Serial.printf("%d, ", micBuf[i]);
        ratiocinateBuf[ratiocinateIndex] = micBuf[i];
        ratiocinateIndex++;
        if (ratiocinateIndex >= ratiocinateBufSize)
        {
            ratiocinate(ratiocinateBuf, ratiocinateBufSize);
            ratiocinateIndex = 0;
        }
    }
}