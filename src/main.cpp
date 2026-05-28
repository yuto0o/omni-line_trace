#include <Arduino.h>

// put function declarations here:
// int myFunction(int, int);

// void setup() {
//   // put your setup code here, to run once:
//   int result = myFunction(2, 3);
// }

// void loop() {
//   // put your main code here, to run repeatedly:
// }

// // put function definitions here:
// int myFunction(int x, int y) {
//   return x + y;
// }

// #define TEST 6
// void setup() {
//     // put your setup code here, to run once:
//     pinMode(TEST, OUTPUT);
// }

// void loop() {
//     // put your main code here, to run repeatedly:
//     digitalWrite(TEST, HIGH);
//     delay(1000);
//     digitalWrite(TEST, LOW);
//     delay(1000);
// }
// #include <Arduino.h>

// #include <Servo.h>
// // サーボモーター用の標準設計図（ライブラリ）を読み込む

// Servo myServo; // サーボを操縦するための「リモコン」を準備する（実体化）

// const int servoPin = 9; // サーボを繋いだピン番号（D9）

// void setup() {
//     // 起動時に1回だけ実行される設定
//     myServo.attach(servoPin); // 「このリモコンはD9ピンのサーボ用だよ」と紐づける

//     myServo.write(0); // まず0度の位置に動かす
//     delay(1000);      // 最初の位置につくまで1秒（1000ミリ秒）待つ
// }

// void loop() {
//     // ずっと繰り返されるメインの処理

//     // 0度から180度まで、1度ずつ角度を増やしながら動かす
//     for (int angle = 0; angle <= 180; angle += 1) {
//         myServo.write(angle); // 指定した角度へ動かす
//         // delay(15);            // モーターが物理的に動くための時間を少し待つ
//     }

//     // 180度から0度まで、1度ずつ角度を減らしながら戻す
//     for (int angle = 180; angle >= 0; angle -= 1) {
//         myServo.write(angle);
//         // delay(15);
//     }
// }
// #define LED_PIN 6
// #define MEASURE_CYCLE 100
// const int servoPin = 9; // サーボを繋いだピン番号（D9）
// Servo myServo; // サーボを操縦するための「リモコン」を準備する（実体化）

// void setup() {
//     pinMode(LED_PIN, OUTPUT);
//     myServo.attach(servoPin); // 「このリモコンはD9ピンのサーボ用だよ」と紐づける

//     //     myServo.write(0); // まず0度の位置に動かす
//     Serial.begin(9600); // 9600という速度でパソコンと通信を開始
// }

// void loop() {
//     // 1. アナログ値を1回だけ読み取って、整数型(int)の変数「sensorValue」に入れる
//     int sensorValue = analogRead(A0);

//     // 2. 変数の中身をパソコンに送信して表示する
//     Serial.println(sensorValue);

//     // 3. 同じ変数をif文の判定に使う
//     if (sensorValue > 90) {
//         digitalWrite(LED_PIN, LOW); // LEDを消灯
//         myServo.write(180);         // 指定した角度へ動かす
//     } else {
//         digitalWrite(LED_PIN, HIGH); // LEDを点灯
//         myServo.write(0);            // 0度の位置に動かす
//     }

//     delay(MEASURE_CYCLE); // 測定間隔（重複していたので1つにまとめました）
// }

// これ以降がサーボです
// #define LED_PIN 6
// #define MEASURE_CYCLE 100
// const int servoPin = 9; // サーボを繋いだピン番号（D9）
// Servo myServo; // サーボを操縦するための「リモコン」を準備する（実体化）

// void setup() {
//     pinMode(LED_PIN, OUTPUT);
//     myServo.attach(servoPin); // 「このリモコンはD9ピンのサーボ用だよ」と紐づける

//     //     myServo.write(0); // まず0度の位置に動かす
//     Serial.begin(9600); // 9600という速度でパソコンと通信を開始
// }

// void loop() {
//     // 1. アナログ値を1回だけ読み取って、整数型(int)の変数「sensorValue」に入れる
//     int sensorValue = analogRead(A0);

//     // 2. 変数の中身をパソコンに送信して表示する
//     Serial.println(sensorValue);

//     // 3. 同じ変数をif文の判定に使う
//     if (sensorValue > 90) {
//         digitalWrite(LED_PIN, LOW); // LEDを消灯
//         myServo.write(180);         // 指定した角度へ動かす
//     } else {
//         digitalWrite(LED_PIN, HIGH); // LEDを点灯
//         myServo.write(0);            // 0度の位置に動かす
//     }

//     delay(MEASURE_CYCLE); // 測定間隔（重複していたので1つにまとめました）
// }

// ここから音声
#include "test_LED_servo.h" // 作成した別ファイルを読み込む
#include <Arduino.h>
#include <Servo.h>

Servo myServo;
const int servoPin = 9;
#define LED_PIN 3
#define GREEN_PIN 5
#define BLUE_PIN 6
const int leds[] = {LED_PIN, GREEN_PIN, BLUE_PIN};

void test_pin_and_servo() {
    for (size_t i = 0; i < 5; i++) {
        for (int pin : leds) {
            digitalWrite(pin, HIGH);
            delay(100);
            digitalWrite(pin, LOW);
        };
    }

    for (int pin : leds) {
        digitalWrite(pin, HIGH);
    }
    delay(1000);

    for (int pin : leds) {
        digitalWrite(pin, LOW);
    }
    for (int angle = 0; angle <= 180; angle += 60) {
        myServo.write(angle); // 指定した角度へ動かす
        delay(200);           // モーターが物理的に動くための時間を少し待つ
    }
};
void setup() {
    myServo.attach(servoPin);

    // test_pin_and_servo();
    // delay(500);
    while (run_startup_test() == false) {
    }

    myServo.write(90); // 最初は真ん中（90度）で待機

    // パソコンとの通信を開始（スピードは 9600）
    Serial.begin(9600);
}

void loop() {
    // パソコンからデータが届いているか確認
    if (Serial.available() > 0) {
        // 届いたデータを1文字読み込む
        char command = Serial.read();
        Serial.println(command); // 受け取った文字をパソコンに表示（確認用）);
        // 文字に応じてサーボの角度を変える
        if (command == 'R') {
            myServo.write(0); // 右へ
        } else if (command == 'L') {
            myServo.write(180); // 左へ
        } else if (command == 'C') {
            myServo.write(90); // 中央へ（確認用）
        }
    }
}