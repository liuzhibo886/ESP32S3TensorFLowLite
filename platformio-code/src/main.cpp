#include <Arduino.h>
#include "LzbEsp32ArduTFLite.h"
#include "LzbNS4168IMP441.h"
#include <ArduinoLog.h>

void setup()
{
    Serial.begin(115200);
    delay(20);
        // 设置日志级别
    Log.begin(LOG_LEVEL_INFO, &Serial);
    Log.infoln("启动...");

    LzbNS4168IMP441::init(6, 5, 7, 4);
    LzbEsp32ArduTFLite::init();
}
void loop()
{
    LzbNS4168IMP441::loop();
}