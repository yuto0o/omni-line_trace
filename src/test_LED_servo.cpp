

#include "test_LED_servo.h" // さっき作った自分のヘッダーを読み込む

// 関数の実体（前回作成したものをそのまま貼り付け）
bool run_startup_test() {
    static unsigned long lastLEDTime = 0;
    static unsigned long lastServoTime = 0;

    static int ledIndex = 0;
    static int ledState = LOW;
    static int ledLoopCount = 0;
    static int servoAngle = 0;

    unsigned long currentTime = millis();

    bool isLedDone = false;
    bool isServoDone = false;

    // --- LEDの制御 ---
    if (ledLoopCount < 10) {
        if (currentTime - lastLEDTime >= 50) {
            lastLEDTime = currentTime;
            int currentPin = leds[ledIndex];

            if (ledState == LOW) {
                digitalWrite(currentPin, HIGH);
                ledState = HIGH;
            } else {
                digitalWrite(currentPin, LOW);
                ledState = LOW;
                ledIndex = (ledIndex + 1) % 3;
                ledLoopCount++;
            }
        }
    } else if (ledLoopCount == 10) {
        for (int pin : leds) {
            digitalWrite(pin, HIGH);
        }
        lastLEDTime = currentTime;
        ledLoopCount++;
    } else if (ledLoopCount == 11) {
        if (currentTime - lastLEDTime >= 1000) {
            for (int pin : leds) {
                digitalWrite(pin, LOW);
            }
            ledLoopCount++;
        }
    } else {
        isLedDone = true;
    }

    // --- サーボの制御 ---
    if (servoAngle <= 180) {
        if (currentTime - lastServoTime >= 200) {
            lastServoTime = currentTime;
            myServo.write(servoAngle);
            servoAngle += 60;
        }
    } else {
        isServoDone = true;
    }

    return (isLedDone && isServoDone);
}