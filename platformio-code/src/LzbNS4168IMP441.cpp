
#include <Arduino.h>
#include <ArduinoLog.h>
#include "driver/i2s.h"
#include "LzbNS4168IMP441.h"

#include "Audio.h"
#include "LzbEsp32ArduTFLite.h"

#define SAMPLE_RATE 16000
#define DMA_BUF_LEN 256
#define DMA_BUF_COUNT 8

// 录音
int16_t LzbNS4168IMP441::mic_buffer[1024] = {0};
int16_t LzbNS4168IMP441::ref_buffer[1024] = {0};

// 语音延迟用这个
// #define DMA_BUF_LEN 128
// #define DMA_BUF_COUNT 4

// 静态成员变量定义
int LzbNS4168IMP441::I2S_BCLK_PIN = 0;
int LzbNS4168IMP441::I2S_LRCK_PIN = 0;
int LzbNS4168IMP441::I2S_DOUT_PIN = 0;
int LzbNS4168IMP441::I2S_DIN_PIN = 0;

Audio LzbNS4168IMP441::audio; // 音频播放对象

// 回音消除
#define AEC_TAPS 128
#define AEC_MU 0.0000008f
static float aec_w[AEC_TAPS] = {0};
static float aec_x[AEC_TAPS] = {0};

int16_t LzbNS4168IMP441::nlms_process(int16_t mic, int16_t ref)
{
    // 更新参考信号队列
    for (int i = AEC_TAPS - 1; i > 0; i--)
        aec_x[i] = aec_x[i - 1];

    aec_x[0] = (float)ref;

    // 计算滤波输出
    float y = 0;
    for (int i = 0; i < AEC_TAPS; i++)
        y += aec_w[i] * aec_x[i];

    float e = (float)mic - y;

    // 计算归一化项
    float norm = 0;
    for (int i = 0; i < AEC_TAPS; i++)
        norm += aec_x[i] * aec_x[i];

    norm += 1e-9f;

    // 更新权重
    float step = AEC_MU / norm;
    for (int i = 0; i < AEC_TAPS; i++)
        aec_w[i] += step * e * aec_x[i];

    return (int16_t)e;
}

void audio_info_callback(const char *info)
{
    audio_info(info);
}

void LzbNS4168IMP441::initI2S()
{
    // NS4168只支持16BIT 24BIT 32BIT
    i2s_config_t i2s_config = {
        .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX | I2S_MODE_RX),
        .sample_rate = SAMPLE_RATE,
        // 32bit 有点浪费算力
        //  .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
        .bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT,
        .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,
        .communication_format = I2S_COMM_FORMAT_STAND_I2S,
        .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
        .dma_buf_count = DMA_BUF_COUNT,
        .dma_buf_len = DMA_BUF_LEN,
        .use_apll = false,
        .tx_desc_auto_clear = true,
        .fixed_mclk = 0};

    i2s_driver_uninstall(I2S_NUM_0);
    esp_err_t err = i2s_driver_install(I2S_NUM_0, &i2s_config, 0, NULL);
    if (err != ESP_OK)
    {
        Log.infoln("IMMP441初始化失败 %d\n", err);
        Log.infoln("BCLK: %d, LRCK: %d, DOUT: %d, DIN: %d\n",
                   I2S_BCLK_PIN, I2S_LRCK_PIN, I2S_DOUT_PIN, I2S_DIN_PIN);
        Log.infoln("I2S配置: sample_rate=%d, bits_per_sample=%d, channel_format=%d\n",
                   i2s_config.sample_rate,
                   i2s_config.bits_per_sample,
                   i2s_config.channel_format);

        return;
    }
    // I2SSetRead();
    memset(mic_buffer, 0, sizeof(mic_buffer));
    memset(ref_buffer, 0, sizeof(ref_buffer));
    i2s_pin_config_t pin_config = {
        .bck_io_num = I2S_BCLK_PIN,
        .ws_io_num = I2S_LRCK_PIN,
        .data_out_num = I2S_DOUT_PIN,
        .data_in_num = I2S_DIN_PIN};

    i2s_set_pin(I2S_NUM_0, &pin_config);
    i2s_zero_dma_buffer(I2S_NUM_0);
}

// 初始化函数（静态方法）
void LzbNS4168IMP441::init(int bclk, int lrck, int dout, int din)
{
    // 更新引脚配置
    I2S_BCLK_PIN = bclk;
    I2S_LRCK_PIN = lrck;
    I2S_DOUT_PIN = dout;
    I2S_DIN_PIN = din;

    // 配置 I2S 引脚
    audio.setPinout(I2S_BCLK_PIN, I2S_LRCK_PIN, I2S_DOUT_PIN, I2S_DIN_PIN);
    // 设置音量 (0-21)
    audio.setVolume(15);
    // NS4168 特定优化设置
    audio.forceMono(true); // 强制单声道，合并左右声道增加音量
    audio.setBalance(0);   // 平衡调节 (-10到10)
    initI2S();
}

void LzbNS4168IMP441::loopRead()
{
    size_t bytes_read = 0;
    size_t bytes_written = 0;
    // 读麦克风
    i2s_read(I2S_NUM_0,
             (void *)mic_buffer,
             sizeof(mic_buffer),
             &bytes_read,
             portMAX_DELAY);

    int samples = bytes_read / sizeof(int16_t);

    // // 应用麦克风增益
    // float MIC_GAIN = 4.0f; // 增益系数：1.0=原始，2.0=放大 2 倍，4.0=放大 4 倍
    // for (int i = 0; i < samples; i++)
    // {
    //     int32_t mic = mic_buffer[i];

    //     // 应用增益并限制在 int32 范围内
    //     int32_t amplified = (int32_t)((float)mic * MIC_GAIN);

    //     // 限幅处理，防止溢出
    //     if (amplified > INT32_MAX)
    //         amplified = INT32_MAX;
    //     if (amplified < INT32_MIN)
    //         amplified = INT32_MIN;

    //     mic_buffer[i] = amplified;

    //     int32_t ref = ref_buffer[i]; // 播放参考信号
    //     mic_buffer[i] = nlms_process(mic_buffer[i], ref);
    // }

    // for (int i = 0; i < samples; i++)
    // {
    //     int16_t mic = mic_buffer[i];
    //     int16_t ref = ref_buffer[i]; // 播放参考信号
    //     mic_buffer[i] = nlms_process(mic, ref);
    // }

    LzbEsp32ArduTFLite::writeBuf(mic_buffer, samples);
    // bool matched = LzbEsp32ArduTFLite::ratiocinate(mic_buffer, 1024);
    // if (matched)
    // {
    //     Log.infoln("检测到唤醒词!");
    // }


    // // 输出消除后的信号
    i2s_write(I2S_NUM_0,
              (const char *)mic_buffer,
              bytes_read,
              &bytes_written,
              portMAX_DELAY);
    // 清除缓存
    // memset(mic_buffer, 0, sizeof(mic_buffer));
    // memset(ref_buffer, 0, sizeof(ref_buffer));
}

void LzbNS4168IMP441::loop()
{
    loopRead();
}
