#include "pca9685.h"
#include "new_leggroup.h"
#include "phase.h"
#include "phasemap.h"
#include "command_layer.h"

/*
 * 六足机器人三角步态测试(使用CommandLayer)
 * 
 * 从右侧看，足端顺时针行走：
 * LiftFront(前抬) → BackSwing(后摆) → LandBack(后放) → ForwardPush(前推)
 * 
 * 髋A: 80=后, 90=中, 100=前
 * 膝B: 90=直(下), 100=弯(上)
 * 
 * 初始位置: A=90, B=90(中立)
 * 第一个LiftFront: A平滑转到108(前), B保持不动
 */

// === 步态A组(左前+右中+左后) ===
pca9685 pcaA(PCA_ADDR_GROUP_A);
leggroup legA(pcaA);
phase phaseA(legA);

// === 步态B组(右前+左中+右后) ===
pca9685 pcaB(PCA_ADDR_GROUP_B);
leggroup legB(pcaB);
phase phaseB(legB);

// === 时序命令层 ===
command_layer cmd(phaseA, phaseB);

void setup()
{
  Serial.begin(9600);

  pcaA.begin();
  pcaB.begin();

  // 初始位置：A=90(中立), B=90(中立), C=180
  uint8_t neutral_pos[CH_NUM] = {90, 90, 90, 90, 90, 90, 180, 180, 180, 90, 90, 90, 90, 90, 90, 90};

  Serial.println("=== Init: Motors -> Neutral(90, 90) ===");
  pcaA.set_all_ch(neutral_pos);
  pcaB.set_all_ch(neutral_pos);
  legA.set_origin(neutral_pos);
  legB.set_origin(neutral_pos);

  delay(3000);

  Serial.println("=== Tripod Gait via CommandLayer ===");
  Serial.println("A: Swing(LiftFront->BackSwing) | B: Support(LandBack->ForwardPush)");
  Serial.println("=============================================");

  cmd.start();
}

void loop()
{
  cmd.update();

  static unsigned long last_print = 0;
  if (millis() - last_print >= 400) {
    last_print = millis();

    Serial.print("Cyc="); Serial.print(cmd.cycle_count);
    Serial.print(" T"); Serial.print(cmd.current_timing + 1);
    Serial.print(" A:I"); Serial.print(phaseA.current_sonphaseIndex);
    Serial.print("/"); Serial.print(phaseA.sonPhaseCount);
    Serial.print(" S"); Serial.print(legA.step_process_counts);
    Serial.print("/"); Serial.print(legA.step_counts);
    Serial.print(" Ha"); Serial.print(legA.origin_angle[0]);
    Serial.print(" | B:I"); Serial.print(phaseB.current_sonphaseIndex);
    Serial.print("/"); Serial.print(phaseB.sonPhaseCount);
    Serial.print(" S"); Serial.print(legB.step_process_counts);
    Serial.print("/"); Serial.print(legB.step_counts);
    Serial.print(" Ha"); Serial.println(legB.origin_angle[0]);
  }
}
