#pragma once // ファイルが複数回読み込まれるのを防ぐおまじない
#include <Arduino.h>
#include <Servo.h>

// main.cppで定義する変数（LEDの配列とサーボ）を「別の場所に実体があるよ」と伝える宣言
// ※ 範囲forループ（for (int pin : leds)）を使うため、配列の要素数 [3] を明記する必要があります
extern const int leds[3];
extern Servo myServo;

// 実行する関数の宣言
bool run_startup_test();