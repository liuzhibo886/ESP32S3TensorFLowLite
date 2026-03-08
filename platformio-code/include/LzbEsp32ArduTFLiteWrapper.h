#ifndef LZB_ARDU_TFLITE_WRAPPER_H
#define LZB_ARDU_TFLITE_WRAPPER_H

// 在引入 TFLite 之前，重命名 Log 符号
#define Log TFLITE_LOG_HIDDEN
#define TF_LITE_MICRO_NO_LOGGING 1

#include <ArduTFLite.h>


// 恢复 Log 符号
#undef Log
#undef TF_LITE_MICRO_NO_LOGGING

#endif