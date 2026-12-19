#include <Arduino.h>
#include "line_follow.h"
#include "motor.h"
#include "race_config.h"
#include "sonar.h"
#include "turn_control.h"
#include "wall_control.h"

namespace {
using namespace race;
enum class Stage : uint8_t {
  Init, Calibration, Line, White, Corridor, Turn, Search, Enter, Finished, Fault
};

Stage stage = Stage::Init;
TurnControl gyro;
WallControl wall;
uint32_t since = 0, lastLog = 0, blackSince = 0;
uint8_t turnCount = 0, mask = 0, initFailures = 0;
float globalAngle = 0;
bool tracked = false, black = false;
int leftPwm = 0, rightPwm = 0;

void transition(Stage next) {
  stage = next;
  since = millis();
  leftPwm = rightPwm = 0;
}

void halt(const __FlashStringHelper *reason) {
  motor_stop();
  transition(Stage::Fault);
  Serial.print(F("STOP "));
  Serial.println(reason);
}

bool abortRequested() {
  while (Serial.available()) {
    if (Serial.read() == 'x') {
      halt(F("serial"));
      return true;
    }
  }
  return false;
}

void follow(uint32_t now) {
  const LineCommand cmd = line_follow_update(mask, now);
  if (cmd.action == LINE_LEFT || cmd.action == LINE_RIGHT || cmd.action == LINE_STRAIGHT)
    tracked = true;
  if (mask == 0 && tracked) {
    if (stage != Stage::White) transition(Stage::White);
    const uint32_t elapsed = millis() - since;
    if (elapsed >= whiteExitMs) {
      wall.reset(true);
      transition(Stage::Corridor);
      leftPwm = rightPwm = RACE_CRAWL_PWM;
      return;
    }
    if (elapsed >= whiteSlowMs) {
      leftPwm = rightPwm = RACE_CRAWL_PWM;
      return;
    }
  } else if (stage == Stage::White) {
    transition(Stage::Line);
  }
  leftPwm = cmd.left_pwm;
  rightPwm = cmd.right_pwm;
}

void corridor() {
  wall.poll();
  if (wall.fault) return halt(wall.fault);
  if (wall.phase == WallControl::Phase::Clear) {
    if (turnCount >= turns) return halt(F("route index"));
    if (turnCount == 0) {
      Serial.print(F("entry yaw="));
      if (wall.alignmentValid) Serial.print(wall.entryYaw);
      else Serial.print(F("unavailable"));
      Serial.print(F(" target="));
      Serial.println(route[0] * RACE_TURN_DEG - wall.entryYaw);
    }
    gyro.start(route[turnCount], wall.entryYaw);
    transition(Stage::Turn);
    return;
  }
  leftPwm = wall.leftPwm;
  rightPwm = wall.rightPwm;
}

void sampleGyro() {
  gyro.poll();
  if (gyro.fault) return halt(gyro.fault);
  leftPwm = gyro.leftPwm;
  rightPwm = -leftPwm;
  if (gyro.phase == TurnControl::Phase::Ready) {
    Serial.print(F("bias="));
    Serial.println(gyro.bias);
    transition(Stage::Line);
  } else if (gyro.phase == TurnControl::Phase::Done) {
    globalAngle += gyro.localAngle;
    ++turnCount;
    wall.reset();
    transition(turnCount == turns ? Stage::Search : Stage::Corridor);
    Serial.print(F("turn done "));
    Serial.print(turnCount);
    Serial.print(',');
    Serial.print(gyro.localAngle);
    Serial.print(',');
    Serial.println(globalAngle);
  }
}

void park() {
  if (turnCount != turns) return halt(F("parking index"));
  const uint32_t now = millis();
  if (stage == Stage::Search) {
    if (now - since >= searchTimeoutMs) return halt(F("parking not found"));
    if (mask != LINE_ALL_BLACK) black = false;
    else if (!black) {
      black = true;
      blackSince = now;
    } else if (now - blackSince >= blackMs) {
      transition(Stage::Enter);
    }
  }
  // 避免在定时停车前的最后一次 pulseIn 阻塞到超过目标时刻。
  if (stage == Stage::Enter) {
    const uint32_t elapsed = millis() - since;
    if (elapsed >= parkEnterMs) {
      motor_stop();
      transition(Stage::Finished);
      Serial.println(F("FINISHED"));
      return;
    }
    if (parkEnterMs - elapsed <= 31) {
      leftPwm = rightPwm = parkPwm;
      return;
    }
  }
  wall.poll(true, stage == Stage::Enter);
  if (wall.fault) return halt(wall.fault);
  leftPwm = wall.leftPwm;
  rightPwm = wall.rightPwm;
}

const __FlashStringHelper *stageName() {
  switch (stage) {
    case Stage::Init: return F("INIT");
    case Stage::Calibration: return F("CAL");
    case Stage::Line: return F("LINE");
    case Stage::White: return F("WHITE");
    case Stage::Corridor:
      switch (wall.phase) {
        case WallControl::Phase::Acquire: return F("ACQUIRE");
        case WallControl::Phase::Cruise: return F("WALL");
        case WallControl::Phase::SlowCorrect: return F("WALL_SLOW");
        case WallControl::Phase::Approach: return F("NEAR");
        case WallControl::Phase::Align: return F("ALIGN");
        default: return F("BRAKE");
      }
    case Stage::Turn:
      if (gyro.phase == TurnControl::Phase::Settle) return F("SETTLE");
      return gyro.correcting ? F("CORRECT") : F("TURN");
    case Stage::Search: return F("SEARCH");
    case Stage::Enter: return F("ENTER");
    case Stage::Finished: return F("DONE");
    default: return F("FAULT");
  }
}

void logDistance(const Range &d, uint32_t now, uint16_t freshMs) {
  Serial.print(',');
  if (d.fresh(now, freshMs)) Serial.print(d.mm);
  else Serial.print('-');
}

void report() {
  const uint32_t now = millis();
  if (now - lastLog < logMs || Serial.availableForWrite() < 60) return;
  lastLog = now;
  Serial.print(now);
  Serial.print(',');
  Serial.print(stageName());
  Serial.print(',');
  for (uint8_t bit = 16; bit; bit >>= 1) Serial.print(mask & bit ? '1' : '0');
  logDistance(wall.front, now, RACE_FRONT_FRESH_MS);
  logDistance(wall.left, now, RACE_SIDE_FRESH_MS);
  logDistance(wall.right, now, RACE_SIDE_FRESH_MS);
  Serial.print(',');
  Serial.print(stage == Stage::Turn ? turnCount + 1 : turnCount);
  Serial.print(',');
  // 回调时驱动方向可能与路线方向相反。
  Serial.print(stage == Stage::Turn ? gyro.driveDirection() : 0);
  Serial.print(',');
  Serial.print(gyro.localAngle);
  Serial.print(',');
  Serial.print(globalAngle);
  Serial.print(',');
  Serial.print(leftPwm);
  Serial.print(',');
  Serial.println(rightPwm);
}
}

void setup() {
  motor_init();
  line_follow_init();
  sonar_init();
  Serial.begin(115200);
  Serial.println(F("Keep still 2s. x=stop. mm, '-'=invalid"));
  Serial.println(F("ms,state,bits,F,L,R,turn,dir,local,global,left,right"));
}

void loop() {
  if (stage == Stage::Finished || stage == Stage::Fault || abortRequested()) return;
  const uint32_t now = millis();
  mask = line_follow_read();
  switch (stage) {
    case Stage::Init:
      if (initFailures && now - since < initRetryMs) return;
      if (beginMpu6500()) {
        gyro.calibrate();
        transition(Stage::Calibration);
      } else if (++initFailures > RACE_IMU_RETRIES) {
        halt(F("IMU init"));
      } else {
        since = millis();
        Serial.println(F("retry IMU init"));
      }
      break;
    case Stage::Calibration:
    case Stage::Turn: sampleGyro(); break;
    case Stage::Line:
    case Stage::White: follow(now); break;
    case Stage::Corridor: corridor(); break;
    case Stage::Search:
    case Stage::Enter: park(); break;
    default: return;
  }
  // 再检查一次，覆盖单次测距和 I²C 读帧期间收到的急停。
  if (stage == Stage::Fault || stage == Stage::Finished || abortRequested()) return;
  leftPwm = constrain(leftPwm, -255, 255);
  rightPwm = constrain(rightPwm, -255, 255);
  if (!leftPwm && !rightPwm) motor_stop();
  else motor_drive(leftPwm, rightPwm);
  if (gyro.warn) {
    gyro.warn = false;
    Serial.println(F("IMU interrupted, motors off"));
  }
  report();
}
