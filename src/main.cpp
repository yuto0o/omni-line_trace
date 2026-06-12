#include <Arduino.h>

#include <AccelStepper.h>

// ピン設定
const int DIR_1 = 13;
const int STEP_1 = 12; // モーター1（例：後輪）
const int DIR_2 = 11;
const int STEP_2 = 10; // モーター2（例：左前輪）
const int DIR_3 = 9;
const int STEP_3 = 8; // モーター3（例：右前輪）

AccelStepper stepper_1(AccelStepper::DRIVER, STEP_1, DIR_1);
AccelStepper stepper_2(AccelStepper::DRIVER, STEP_2, DIR_2);
AccelStepper stepper_3(AccelStepper::DRIVER, STEP_3, DIR_3);

// 動作の順番を管理する変数（ステートマシン）
int stepState = 0;

void setup() {
    stepper_1.setMaxSpeed(4000);
    stepper_1.setAcceleration(2000);
    stepper_2.setMaxSpeed(4000);
    stepper_2.setAcceleration(2000);
    stepper_3.setMaxSpeed(4000);
    stepper_3.setAcceleration(2000);
}

void loop() {
    // 3つのモーターがすべて目標位置に到着しているか確認
    if (stepper_1.distanceToGo() == 0 && stepper_2.distanceToGo() == 0 &&
        stepper_3.distanceToGo() == 0) {

        delay(500); // 動きの区切りがわかりやすいように0.5秒待つ

        // 状態（stepState）に合わせて次の動作を指示する
        switch (stepState) {
        case 0:
            // ① まっすぐ少し進む
            // 右方向=0, 前方向=2000, 右回転=0
            moveOmni(0, 2000, 0);
            stepState = 1; // 次の状態へ
            break;

        case 1:
            // ② 右に少し移動する
            // 右方向=2000, 前方向=0, 右回転=0
            moveOmni(2000, 0, 0);
            stepState = 2; // 次の状態へ
            break;

        case 2:
            // ③ 右に90度自転する
            // 右方向=0, 前方向=0, 右回転=2000 (※90度になるよう値は実機で調整してください)
            moveOmni(0, 0, 2000);
            stepState = 0; // ①に戻って繰り返す
            break;
        }
    }

    // 常にrun()を呼び出してモーターを動かす
    stepper_1.run();
    stepper_2.run();
    stepper_3.run();
}

// オムニホイールの移動計算関数（相対移動）
// x: 右方向の移動量, y: 前方向の移動量, w: 右回転の移動量
void moveOmni(float x, float y, float w) {
    // 【重要】
    // 以下の計算式は「モーター1が真後ろ」「モーター2が左前」「モーター3が右前」
    // に120度間隔で配置されている場合の標準的な比率です。
    // ※実機のモーター配線や配置によって動く方向が逆になる場合があるため、
    //   意図しない方向に動く場合は + と - を入れ替えて調整してください。

    float steps_1 = -x + w;
    float steps_2 = 0.5 * x - 0.866 * y + w;
    float steps_3 = 0.5 * x + 0.866 * y + w;

    // moveTo(絶対位置)ではなく、move(現在地からの相対位置)を使う
    stepper_1.move((long)steps_1);
    stepper_2.move((long)steps_2);
    stepper_3.move((long)steps_3);
}