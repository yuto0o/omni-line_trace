#include <Arduino.h>
#include <AccelStepper.h>

namespace
{

  const int DIR_1 = 13;
  const int STEP_1 = 12;
  const int DIR_2 = 11;
  const int STEP_2 = 10;
  const int DIR_3 = 9;
  const int STEP_3 = 8;

  const int SENSOR_PINS[] = {A0, A1, A2, A3, A4, A5};
  const int SENSOR_COUNT = sizeof(SENSOR_PINS) / sizeof(SENSOR_PINS[0]);
  const int START_BUTTON_PIN = 2;

  // 明るいほど値が高く、ラインが黒色（暗い）ため、黒で反応させる場合はfalse
  const bool SENSOR_BLACK_HIGH = false;

  // --- 機体パラメータ ---
  const float SENSOR_RADIUS = 70.0f;   // センサーの配置半径 (mm)
  const float WHEEL_DISTANCE = 120.0f; // オムニホイールの中心からの距離 (mm)
  const float LINE_WIDTH = 20.0f;

  // ★ホイール径48mmの適用
  const float WHEEL_DIAMETER = 48.0f;
  // モーター1回転あたりのステップ数 (ドライバのマイクロステップ設定に依存。A4988の16分割なら 200 * 16 = 3200)
  // 実機のドライバ設定に合わせて変更してください。
  const float STEPS_PER_REV = 200.0f;

  // mm/s を steps/s に変換するためのスケール
  const float MOTOR_LINEAR_SCALE = STEPS_PER_REV / (PI * WHEEL_DIAMETER);
  const float MOTOR_ROTATION_SCALE = WHEEL_DISTANCE * MOTOR_LINEAR_SCALE;

  // --- 速度・PIDパラメータ ---
  const float MAX_SPEED = 100.0f;
  const float MIN_SPEED = 40.0f;

  // 追従制御用PID
  const float KP = 0.7f;
  const float KI = 0.12f;
  const float KD = 0.0f;
  const float I_THRESHOLD = 0.0f;

  // 減速制御用PID (絶対ズレ量に対するPID)
  const float SPEED_KP = 0.05f;
  const float SPEED_KI = 0.0f;
  const float SPEED_KD = 0.02f;

  // 制御周期10ms (100Hz)
  const float DT_SECONDS = 0.01f;
  const float SPIN_OMEGA = 3.0f;
  const float HEADING_BLEND = 0.249f;
  const float FORCE_LEFT_SPEED = 2.0943951f; // 120度

  const int LOST_THRESHOLD_STEPS = 33;

  const float SENSOR_ACTIVE_THRESHOLD = 0.5f;
  const float SENSOR_CALIBRATION_MS = 1500.0f;
  const float LINE_DEG_TO_RAD = PI / 180.0f;

  // センサーの配置角度 (実機依存)
  const float SENSOR_ANGLES_DEG[] = {60.0f, 0.0f, 300.0f, 240.0f, 180.0f, 120.0f};

  AccelStepper stepper_1(AccelStepper::DRIVER, STEP_1, DIR_1);
  AccelStepper stepper_2(AccelStepper::DRIVER, STEP_2, DIR_2);
  AccelStepper stepper_3(AccelStepper::DRIVER, STEP_3, DIR_3);

  struct Vec2
  {
    float x;
    float y;
  };

  struct ControllerOutput
  {
    Vec2 v_local;
    float omega;
    bool force_left;
    float excess_err;
    float err_integral;
    float dynamic_speed;
  };

  float sensor_min_values[SENSOR_COUNT];
  float sensor_max_values[SENSOR_COUNT];

  float clampFloat(float value, float min_value, float max_value)
  {
    if (value < min_value)
      return min_value;
    if (value > max_value)
      return max_value;
    return value;
  }

  class OmnibotController
  {
  public:
    OmnibotController()
        : local_heading{0.0f, 1.0f}, latest_front_local{0.0f, SENSOR_RADIUS},
          latest_back_local{0.0f, -SENSOR_RADIUS}, prev_err(0.0f),
          err_integral(0.0f), prev_abs_err(0.0f), abs_err_integral(0.0f), front_lost_steps(0) {}

    ControllerOutput update(const int active_sensor_indices[], int active_count,
                            float dt_seconds)
    {
      // 1. 記憶の逆回転
      rotateMemory(-SPIN_OMEGA * dt_seconds);

      // 2. センサー情報の処理
      Vec2 active_positions[SENSOR_COUNT];
      int active_position_count = 0;
      bool front_updated = false;

      for (int i = 0; i < active_count; ++i)
      {
        int idx = active_sensor_indices[i];
        Vec2 sensor_pos = sensorPosition(idx);
        active_positions[active_position_count++] = sensor_pos;

        if (dot(sensor_pos, local_heading) > 0.0f)
        {
          latest_front_local = sensor_pos;
          front_updated = true;
        }
        else
        {
          latest_back_local = sensor_pos;
        }
      }

      if (front_updated)
      {
        front_lost_steps = 0;
      }
      else
      {
        ++front_lost_steps;
      }

      // 3. 進行方向の更新
      Vec2 target_heading = subtract(latest_front_local, latest_back_local);
      if (length(target_heading) > 0.001f)
      {
        target_heading = normalize(target_heading);
      }

      bool is_force_left = false;
      if (front_lost_steps >= LOST_THRESHOLD_STEPS)
      {
        rotateLocalHeading(FORCE_LEFT_SPEED * dt_seconds);
        is_force_left = true;
      }
      else
      {
        local_heading = normalize(add(scale(local_heading, 1.0f - HEADING_BLEND),
                                      scale(target_heading, HEADING_BLEND)));
      }

      // 4. 横ズレに対するPID制御
      Vec2 lateral_dir{-local_heading.y, local_heading.x};

      float err_val = prev_err;
      if (active_position_count > 0)
      {
        Vec2 line_center{0.0f, 0.0f};
        for (int i = 0; i < active_position_count; ++i)
        {
          line_center.x += active_positions[i].x;
          line_center.y += active_positions[i].y;
        }
        line_center.x /= static_cast<float>(active_position_count);
        line_center.y /= static_cast<float>(active_position_count);
        err_val = dot(line_center, lateral_dir);
      }

      float excess_err = 0.0f;
      if (err_val > I_THRESHOLD)
      {
        excess_err = err_val - I_THRESHOLD;
      }
      else if (err_val < -I_THRESHOLD)
      {
        excess_err = err_val + I_THRESHOLD;
      }

      if (excess_err != 0.0f)
      {
        err_integral += excess_err * dt_seconds;
      }
      else
      {
        err_integral = 0.0f;
      }
      err_integral = clampFloat(err_integral, -500.0f, 500.0f);

      float d_err_val = (err_val - prev_err) / dt_seconds;
      prev_err = err_val;

      float correction_speed =
          (KP * err_val) + (KI * err_integral) + (KD * d_err_val);

      // 5. 減速のPID制御
      float abs_err = fabsf(err_val);
      abs_err_integral += abs_err * dt_seconds;
      abs_err_integral = clampFloat(abs_err_integral, 0.0f, 1000.0f);

      float d_abs_err = (abs_err - prev_abs_err) / dt_seconds;
      prev_abs_err = abs_err;

      float speed_reduction = (SPEED_KP * abs_err) + (SPEED_KI * abs_err_integral) + (SPEED_KD * d_abs_err);

      float dynamic_speed = MAX_SPEED - speed_reduction;
      dynamic_speed = clampFloat(dynamic_speed, MIN_SPEED, MAX_SPEED);

      Vec2 v_forward = scale(local_heading, dynamic_speed);
      Vec2 v_lateral = scale(lateral_dir, correction_speed);
      Vec2 v_local = add(v_forward, v_lateral);

      ControllerOutput output;
      output.v_local = v_local;
      output.omega = SPIN_OMEGA;
      output.force_left = is_force_left;
      output.excess_err = excess_err;
      output.err_integral = err_integral;
      output.dynamic_speed = dynamic_speed;
      return output;
    }

  private:
    Vec2 local_heading;
    Vec2 latest_front_local;
    Vec2 latest_back_local;
    float prev_err;
    float err_integral;
    float prev_abs_err;
    float abs_err_integral;
    int front_lost_steps;

    static Vec2 add(Vec2 a, Vec2 b) { return Vec2{a.x + b.x, a.y + b.y}; }
    static Vec2 subtract(Vec2 a, Vec2 b) { return Vec2{a.x - b.x, a.y - b.y}; }
    static Vec2 scale(Vec2 v, float s) { return Vec2{v.x * s, v.y * s}; }
    static float dot(Vec2 a, Vec2 b) { return a.x * b.x + a.y * b.y; }
    static float length(Vec2 v) { return sqrtf(v.x * v.x + v.y * v.y); }

    static Vec2 normalize(Vec2 v)
    {
      float len = length(v);
      if (len <= 0.001f)
      {
        return Vec2{0.0f, 1.0f};
      }
      return Vec2{v.x / len, v.y / len};
    }

    static Vec2 rotateVec(Vec2 v, float angle_rad)
    {
      float c = cosf(angle_rad);
      float s = sinf(angle_rad);
      return Vec2{v.x * c - v.y * s, v.x * s + v.y * c};
    }

    static Vec2 sensorPosition(int index)
    {
      float angle_rad = SENSOR_ANGLES_DEG[index] * LINE_DEG_TO_RAD;
      return Vec2{(float)(SENSOR_RADIUS * cosf(angle_rad)), (float)(SENSOR_RADIUS * sinf(angle_rad))};
    }

    void rotateMemory(float angle_rad)
    {
      local_heading = rotateVec(local_heading, angle_rad);
      latest_front_local = rotateVec(latest_front_local, angle_rad);
      latest_back_local = rotateVec(latest_back_local, angle_rad);
    }

    void rotateLocalHeading(float angle_rad)
    {
      local_heading = rotateVec(local_heading, angle_rad);
      local_heading = normalize(local_heading);
    }
  };

  OmnibotController robot;
  unsigned long last_control_ms = 0;
  unsigned long last_serial_ms = 0;

  void stopMotors()
  {
    stepper_1.setSpeed(0.0f);
    stepper_2.setSpeed(0.0f);
    stepper_3.setSpeed(0.0f);
  }

  float readNormalizedSensor(int index)
  {
    int raw = analogRead(SENSOR_PINS[index]);
    float min_value = sensor_min_values[index];
    float max_value = sensor_max_values[index];

    float normalized = 0.0f;
    if (max_value > min_value + 1.0f)
    {
      normalized = (static_cast<float>(raw) - min_value) / (max_value - min_value);
    }

    normalized = clampFloat(normalized, 0.0f, 1.0f);
    if (!SENSOR_BLACK_HIGH)
    {
      normalized = 1.0f - normalized;
    }
    return normalized;
  }

  void calibrateSensors()
  {
    for (int i = 0; i < SENSOR_COUNT; ++i)
    {
      sensor_min_values[i] = 1023.0f;
      sensor_max_values[i] = 0.0f;
    }

    unsigned long start_time = millis();
    while (millis() - start_time < SENSOR_CALIBRATION_MS)
    {
      for (int i = 0; i < SENSOR_COUNT; ++i)
      {
        int raw = analogRead(SENSOR_PINS[i]);
        if (raw < sensor_min_values[i])
          sensor_min_values[i] = static_cast<float>(raw);
        if (raw > sensor_max_values[i])
          sensor_max_values[i] = static_cast<float>(raw);
      }
      delay(2);
    }

    for (int i = 0; i < SENSOR_COUNT; ++i)
    {
      if (sensor_max_values[i] < sensor_min_values[i] + 50.0f)
      {
        sensor_max_values[i] = sensor_min_values[i] + 50.0f;
      }
    }
  }

  int readActiveSensors(float sensor_values[], int active_sensor_indices[])
  {
    int active_count = 0;
    for (int i = 0; i < SENSOR_COUNT; ++i)
    {
      sensor_values[i] = readNormalizedSensor(i);
      if (sensor_values[i] >= SENSOR_ACTIVE_THRESHOLD)
      {
        active_sensor_indices[active_count++] = i;
      }
    }
    return active_count;
  }

  void moveOmni(float x, float y, float w)
  {
    float motor_x = x * MOTOR_LINEAR_SCALE;
    float motor_y = y * MOTOR_LINEAR_SCALE;
    float motor_w = w * MOTOR_ROTATION_SCALE;

    // ★変更点: Pythonの配列順(60度, 180度, 300度)に合わせた正確な運動学変換
    float speed_1 = -0.866025f * motor_x + 0.5f * motor_y + motor_w;
    float speed_2 = -motor_y + motor_w;
    float speed_3 = 0.866025f * motor_x + 0.5f * motor_y + motor_w;

    stepper_1.setSpeed(speed_1);
    stepper_2.setSpeed(speed_2);
    stepper_3.setSpeed(speed_3);
  }

} // namespace

void setup()
{
  Serial.begin(115200);

  for (int i = 0; i < SENSOR_COUNT; ++i)
  {
    pinMode(SENSOR_PINS[i], INPUT);
  }
  pinMode(START_BUTTON_PIN, INPUT_PULLUP);

  stepper_1.setMaxSpeed(4000);
  stepper_2.setMaxSpeed(4000);
  stepper_3.setMaxSpeed(4000);

  stopMotors();

  Serial.println(F("1. Press button to CALIBRATE."));
  while (digitalRead(START_BUTTON_PIN) == HIGH)
  {
    delay(10);
  }
  delay(50);
  while (digitalRead(START_BUTTON_PIN) == LOW)
  {
    delay(10);
  }

  Serial.println(F("Calibrating... Move robot over the black line for 1.5s!"));
  calibrateSensors();

  Serial.println(F("2. Calibration done. Press button again to RUN."));
  while (digitalRead(START_BUTTON_PIN) == HIGH)
  {
    delay(10);
  }
  delay(50);
  while (digitalRead(START_BUTTON_PIN) == LOW)
  {
    delay(10);
  }

  last_control_ms = millis();
  last_serial_ms = millis();
  Serial.println(F("Line trace START!"));
}

void loop()
{
  unsigned long now_ms = millis();

  while (now_ms - last_control_ms >= 10)
  {
    float sensor_values[SENSOR_COUNT];
    int active_sensor_indices[SENSOR_COUNT];
    int active_count = readActiveSensors(sensor_values, active_sensor_indices);

    ControllerOutput output = robot.update(active_sensor_indices, active_count, DT_SECONDS);

    moveOmni(output.v_local.x, output.v_local.y, output.omega);

    last_control_ms += 10;
  }

  // 非同期ステッピングモーター更新
  stepper_1.runSpeed();
  stepper_2.runSpeed();
  stepper_3.runSpeed();

  // デバッグ用出力 (本番走行時はコメントアウトを推奨)
  if (now_ms - last_serial_ms >= 500)
  {
    Serial.print(F("Spd="));
    Serial.print(stepper_1.speed(), 0);
    last_serial_ms = now_ms;
  }
}