// #include <Arduino.h>

// namespace
// {

//   const int SENSOR_PINS[] = {A0, A1, A2, A3, A4, A5};
//   const int SENSOR_COUNT = sizeof(SENSOR_PINS) / sizeof(SENSOR_PINS[0]);
//   const int START_BUTTON_PIN = 2;

//   // 明るいほど値が高く、ラインが黒色（暗い）ため、黒で反応させる場合はfalse
//   const bool SENSOR_BLACK_HIGH = false;

//   // ★ ここで各センサーの閾値を個別に調整します (S1〜S6の順)
//   // シリアルモニターで Normalized の値を確認しながら、0.0〜1.0 の間で調整してください。
//   const float SENSOR_THRESHOLDS[SENSOR_COUNT] = {
//       0.5f, // S1 (60°)
//       0.5f, // S2 (0° / 前方)
//       0.5f, // S3 (300°)
//       0.5f, // S4 (240°)
//       0.5f, // S5 (180° / 後方)
//       0.5f  // S6 (120°)
//   };

//   const float SENSOR_CALIBRATION_MS = 2000.0f; // 調整しやすいように2秒に延長

//   float sensor_min_values[SENSOR_COUNT];
//   float sensor_max_values[SENSOR_COUNT];

//   // 値のクリッピング関数
//   float clampFloat(float value, float min_value, float max_value)
//   {
//     if (value < min_value)
//       return min_value;
//     if (value > max_value)
//       return max_value;
//     return value;
//   }

//   // センサー値を 0.0 〜 1.0 に正規化して読み取る
//   float readNormalizedSensor(int index, int &raw_out)
//   {
//     raw_out = analogRead(SENSOR_PINS[index]);
//     float min_value = sensor_min_values[index];
//     float max_value = sensor_max_values[index];

//     float normalized = 0.0f;
//     if (max_value > min_value + 1.0f)
//     {
//       normalized = (static_cast<float>(raw_out) - min_value) / (max_value - min_value);
//       // Build a dynamic string (don't use F() macro with concatenation)
//       // Serial.println(String("Raw: ") + String(raw_out) + ", Min: " + String(min_value) + ", Max: " + String(max_value) + ", Normalized: " + String(normalized));
//     }

//     normalized = clampFloat(normalized, 0.0f, 1.0f);
//     if (!SENSOR_BLACK_HIGH)
//     {
//       normalized = 1.0f - normalized; // 黒で1.0に近づくように反転
//     }
//     return normalized;
//   }

//   void calibrateSensors()
//   {
//     for (int i = 0; i < SENSOR_COUNT; ++i)
//     {
//       sensor_min_values[i] = 1023.0f;
//       sensor_max_values[i] = 0.0f;
//     }

//     unsigned long start_time = millis();
//     while (millis() - start_time < SENSOR_CALIBRATION_MS)
//     {
//       for (int i = 0; i < SENSOR_COUNT; ++i)
//       {
//         int raw = analogRead(SENSOR_PINS[i]);
//         if (raw < sensor_min_values[i])
//           sensor_min_values[i] = static_cast<float>(raw);
//         if (raw > sensor_max_values[i])
//           sensor_max_values[i] = static_cast<float>(raw);
//       }
//       delay(2);
//     }

//     // 極端な値を防ぐためのセーフティ
//     for (int i = 0; i < SENSOR_COUNT; ++i)
//     {
//       if (sensor_max_values[i] < sensor_min_values[i] + 50.0f)
//       {
//         sensor_max_values[i] = sensor_min_values[i] + 50.0f;
//       }
//     }
//   }

// } // namespace

// void setup()
// {
//   Serial.begin(115200);

//   for (int i = 0; i < SENSOR_COUNT; ++i)
//   {
//     pinMode(SENSOR_PINS[i], INPUT);
//   }
//   pinMode(START_BUTTON_PIN, INPUT_PULLUP);

//   Serial.println(F("========================================"));
//   Serial.println(F("フォトリフレクタ 個別閾値テストファームウェア"));
//   Serial.println(F("========================================"));
//   Serial.println(F("ボタンを押すとキャリブレーションを開始します。"));
//   Serial.println(F("ロボットをライン上で左右に動かして、すべてのセンサーに白と黒を読ませてください。"));

//   while (digitalRead(START_BUTTON_PIN) == HIGH)
//   {
//     delay(10);
//   }
//   delay(50);
//   while (digitalRead(START_BUTTON_PIN) == LOW)
//   {
//     delay(10);
//   }

//   Serial.println(F("キャリブレーション中... (2秒間)"));
//   calibrateSensors();
//   Serial.println(F("キャリブレーション完了。データ出力を開始します。\n"));

//   // キャリブレーション結果の表示
//   for (int i = 0; i < SENSOR_COUNT; ++i)
//   {
//     Serial.print(F("Sensor S"));
//     Serial.print(i );
//     Serial.print(F(" -> Min: "));
//     Serial.print(sensor_min_values[i], 0);
//     Serial.print(F(", Max: "));
//     Serial.println(sensor_max_values[i], 0);
//   }
//   Serial.println(F("\nシリアルプロッタ用にフォーマットされた出力（Raw, Normalized, Active）を開始します。"));
//   delay(2000);
// }

// void loop()
// {
//   // シリアルプロッタ (Serial Plotter) で見やすいフォーマットで出力
//   // 以下のコメントアウトを切り替えることで、シリアルモニター用とプロッタ用を変更できます。

//   // --- パターンA: シリアルプロッタ用 (グラフで重ねて見たい場合) ---
//   for (int i = 0; i < SENSOR_COUNT; ++i)
//   {
//     int raw_val = 0;
//     float norm_val = readNormalizedSensor(i, raw_val);
//     bool is_active = (norm_val >= SENSOR_THRESHOLDS[i]);

//     Serial.print(F("S"));
//     Serial.print(i );
//     Serial.print(F("_Norm:"));
//     Serial.print(norm_val, 2);
//     Serial.print(F(","));
//     Serial.print(F("S"));
//     Serial.print(i );
//     Serial.print(F("_Active:"));
//     Serial.print(is_active ? 1.0f : 0.0f);

//     if (i < SENSOR_COUNT - 1)
//       Serial.print(F(","));
//   }
//   Serial.println();

//   /*
//   // --- パターンB: シリアルモニター用 (数値をじっくりテキストで見たい場合) ---
//   for (int i = 0; i < SENSOR_COUNT; ++i) {
//     int raw_val = 0;
//     float norm_val = readNormalizedSensor(i, raw_val);
//     bool is_active = (norm_val >= SENSOR_THRESHOLDS[i]);

//     Serial.print(F("S")); Serial.print(i + 1);
//     Serial.print(F("[Raw:")); Serial.print(raw_val);
//     Serial.print(F(", Norm:")); Serial.print(norm_val, 2);
//     Serial.print(F(" -> ")); Serial.print(is_active ? F("BLACK(1)") : F("WHITE(0)"));
//     Serial.print(F("]  "));
//   }
//   Serial.println();
//   */

//   delay(50); // 20Hzの周期で画面を更新
// }


// // #include <Arduino.h>

// // const int SENSOR_PINS[] = {A0, A1, A2, A3, A4, A5};
// // const int SENSOR_COUNT = sizeof(SENSOR_PINS) / sizeof(SENSOR_PINS[0]);

// // void setup() {
// //   // 通信速度を115200に設定
// //   Serial.begin(115200);

// //   // センサーピンの初期化
// //   for (int i = 0; i < SENSOR_COUNT; ++i) {
// //     pinMode(SENSOR_PINS[i], INPUT);
// //   }
  
// //   Serial.println(F("Raw Sensor Value Test Started."));
// //   Serial.println(F("S1(60), S2(0), S3(300), S4(240), S5(180), S6(120)"));
// //   delay(1000);
// // }

// // void loop() {
// //   // シリアルプロッタで複数のグラフを同時に描画するためのフォーマットで出力します
// //   for (int i = 0; i < SENSOR_COUNT; ++i) {
// //     int raw_val = analogRead(SENSOR_PINS[i]);
    
// //     // "S1:1023" のような形式で出力
// //     Serial.print(F("S")); 
// //     Serial.print(i ); 
// //     Serial.print(F(":"));
// //     Serial.print(raw_val);
    
// //     // 最後のセンサー以外はカンマとスペースを追加
// //     if (i < SENSOR_COUNT - 1) {
// //       Serial.print(F(", "));
// //     }
// //   }
// //   // 最後に改行
// //   Serial.println();

// //   // 更新頻度の調整 (50ms = 20Hz)
// //   // 値の動きが速すぎて見づらい場合は、この値を100や200に増やしてください
// //   delay(50);
// // }


#include <Arduino.h>

namespace
{

  const int SENSOR_PINS[] = {A0, A1, A2, A3, A4, A5};
  const int SENSOR_COUNT = sizeof(SENSOR_PINS) / sizeof(SENSOR_PINS[0]);
  const int START_BUTTON_PIN = 2;

  // 明るいほど値が高く、ラインが黒色（暗い）ため、黒で反応させる場合はfalse
  const bool SENSOR_BLACK_HIGH = false;

  // ★ ここで判定用の固定閾値を設定します
  const int THRESHOLD = 500;

} // namespace

void setup()
{
  Serial.begin(115200);

  for (int i = 0; i < SENSOR_COUNT; ++i)
  {
    pinMode(SENSOR_PINS[i], INPUT);
  }
  pinMode(START_BUTTON_PIN, INPUT_PULLUP);

  Serial.println(F("========================================"));
  Serial.println(F("フォトリフレクタ 固定閾値(500) テスト"));
  Serial.println(F("========================================"));
  Serial.println(F("ボタンを押すとデータ出力を開始します。"));

  // ボタンが押されるのを待機
  while (digitalRead(START_BUTTON_PIN) == HIGH)
  {
    delay(10);
  }
  delay(50); // チャタリング防止
  while (digitalRead(START_BUTTON_PIN) == LOW)
  {
    delay(10);
  }

  Serial.println(F("\nデータ出力を開始します。"));
  delay(1000);
}

void loop()
{
  // --- パターンA: シリアルプロッタ用 (グラフで重ねて見たい場合) ---
  for (int i = 0; i < SENSOR_COUNT; ++i)
  {
    int raw_val = analogRead(SENSOR_PINS[i]);
    
    // 黒で値が低くなる(SENSOR_BLACK_HIGH == false)場合は、閾値未満でActive(1)とする
    bool is_active = SENSOR_BLACK_HIGH ? (raw_val >= THRESHOLD) : (raw_val < THRESHOLD);

    Serial.print(F("S"));
    Serial.print(i);
    Serial.print(F("_Raw:"));
    Serial.print(raw_val);
    Serial.print(F(",S"));
    Serial.print(i);
    Serial.print(F("_Active:"));
    Serial.print(is_active ? 1 : 0);

    if (i < SENSOR_COUNT - 1)
      Serial.print(F(","));
  }
  Serial.println();

  /*
  // --- パターンB: シリアルモニター用 (数値をじっくりテキストで見たい場合) ---
  for (int i = 0; i < SENSOR_COUNT; ++i) {
    int raw_val = analogRead(SENSOR_PINS[i]);
    bool is_active = SENSOR_BLACK_HIGH ? (raw_val >= THRESHOLD) : (raw_val < THRESHOLD);

    Serial.print(F("S")); Serial.print(i);
    Serial.print(F("[Raw:")); Serial.print(raw_val);
    Serial.print(F(" -> ")); Serial.print(is_active ? F("BLACK(1)") : F("WHITE(0)"));
    Serial.print(F("]  "));
  }
  Serial.println();
  */

  delay(50); // 20Hzの周期で画面を更新
}