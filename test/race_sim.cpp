// 直接驱动正式 setup/loop，保留实际循迹、寄存器解码、测距时序与转角算法。
// 每个场景独立进程，等价于复位。运行 test/run_sim.ps1。
#include <Arduino.h>
#include <Wire.h>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <utility>
#include "../src/main.cpp"

SimSerial Serial;
SimWire Wire;
uint32_t clockMs = 0;
namespace {
uint8_t bits = 0;
int motorL = 0, motorR = 0;
float frontCm = 85, leftCm = 35.36f, rightCm = 35.36f;
std::string pings;
bool abortOnPing = false;
int sign = -1;
void rate(float dps) {
  Wire.word(0x47, int16_t(std::round((dps + 1) * sign * 131)));
}
void tick(uint32_t ms = 10) {
  clockMs += ms;
  loop();
}
void stopped() { assert(!motorL && !motorR); }
void locked(Stage expected = Stage::Fault) {
  assert(stage == expected);
  stopped();
  Wire.connected = true;
  Wire.shortRead = false;
  bits = LINE_CENTERED;
  for (int i = 0; i < 10; ++i) {
    tick(500);
    stopped();
    assert(stage == expected);
  }
}
void boot() {
  Wire.registers[0x75] = 0x70;
  Wire.registers[0x3A] = 1;
  Wire.word(0x3F, -sign * 16384);
  rate(0);
  setup();
  loop();
  assert(stage == Stage::Calibration);
  for (int i = 0; i < 200; ++i) {
    tick();
    stopped();
  }
  assert(stage == Stage::Line && std::fabs(gyro.bias - 1) < 0.001f);
}

void exitLine() {
  const int reads = Wire.attempts;
  tick(500);
  stopped();
  assert(stage == Stage::Line);
  bits = LINE_CENTERED;
  tick();
  assert(motorL == 200 && motorR == 200);
  bits = 0x18;
  tick();
  assert(motorL == 255 && motorR == 20);
  bits = 0;
  tick();
  tick(70);
  assert(motorL == 123 && motorR == 7);
  bits = 4;
  tick();
  tick(250);
  assert(stage == Stage::Line);
  stopped();
  bits = LINE_CENTERED;
  tick();
  bits = 0;
  tick();
  tick(199);
  assert(stage == Stage::White && motorL == RACE_CRAWL_PWM && motorR == RACE_CRAWL_PWM);
  bits = 0x10;
  tick();
  assert(stage == Stage::Line && motorL == 255 && motorR == 140);
  bits = 0;
  tick();
  tick(99);
  assert(motorL == 84 && motorR == 46);
  tick(1);
  assert(motorL == RACE_CRAWL_PWM && motorR == RACE_CRAWL_PWM);
  tick(99);
  assert(stage == Stage::White && motorL == RACE_CRAWL_PWM);
  tick(1);
  assert(stage == Stage::Corridor && !turnCount);
  assert(Wire.attempts == reads && pings.empty());
}

void finishScan() {
  for (int i = 0; i < 6 && wall.phase == WallControl::Phase::Align; ++i) {
    stopped();
    tick(RACE_PING_MS);
  }
  stopped();
  assert(stage == Stage::Turn);
}

void approach() {
  const int reads = Wire.attempts;
  frontCm = 85;
  pings.clear();
  bits = LINE_ALL_BLACK; // 第八弯前全黑不触发停车。
  tick();
  tick(60);
  tick(60);
  tick(60);
  assert(stage == Stage::Corridor && pings == "FLFR");
  assert(motorL == RACE_CRUISE_PWM && motorR == RACE_CRUISE_PWM);
  frontCm = 44;
  tick(60);
  assert(motorL == RACE_APPROACH_PWM && motorR == RACE_APPROACH_PWM);
  frontCm = 22;
  tick(60);
  tick(60);
  assert(wall.phase == WallControl::Phase::Brake);
  stopped();
  frontCm = 20;
  tick(60);
  tick(60);
  assert(stage == Stage::Corridor);
  tick(60);
  if (turnCount > 0) assert(stage == Stage::Turn); // 只有首弯需要停车测偏角。
  finishScan();
  assert(Wire.attempts == reads);
  stopped();
  rate(0);
  tick();
  assert(gyro.localAngle == 0);
  assert(motorL == RACE_TURN_PWM * route[turnCount] && motorR == -motorL);
}

void runRoute() {
  const int directions[] = {-1,-1,-1,1,1,-1,-1,1};
  float total = 0;
  for (int i = 0; i < 8; ++i) {
    assert(turnCount == i && stage == Stage::Corridor && wall.front.mm == 0);
    approach();
    assert(gyro.targetAngle == 90 * directions[i]);
    const auto before = pings.size();
    bool braked = false;
    for (int k = 0; k < 250 && stage == Stage::Turn; ++k) {
      if (motorL) {
        assert(!braked && motorL == directions[i] * RACE_TURN_PWM && motorR == -motorL);
        assert(gyro.localAngle * directions[i] < 90);
      } else {
        stopped();
        assert(gyro.localAngle * directions[i] >= 90);
        braked = true;
      }
      rate(motorL ? directions[i] * 120 : 0);
      tick();
    }
    assert(braked && turnCount == i + 1 && pings.size() == before);
    assert(std::fabs(gyro.localAngle - 90 * directions[i]) <= 3);
    total += gyro.localAngle;
    assert(std::fabs(total - globalAngle) < 0.01f);
    stopped();
  }
  assert(stage == Stage::Search);
  frontCm = 0; // 停车区前方无木板。
  bits = 0;
  tick();
}

void checkCorrectedTurn(int direction, int num) {
  assert(stage == Stage::Turn && gyro.correcting);
  assert(gyro.driveDirection() == direction);
  assert(motorL == direction * RACE_TURN_PWM && motorR == -motorL);
  const float target = gyro.targetAngle;
  const auto before = pings.size();
  for (int i = 0; i < 150 && stage == Stage::Turn; ++i) {
    assert(turnCount == num);
    rate(motorL ? direction * 100 : 0);
    tick();
  }
  assert(turnCount == num + 1 && stage == Stage::Corridor);
  assert(std::fabs(gyro.localAngle - target) <= RACE_TURN_TOLERANCE_DEG);
  assert(pings.size() == before && !wall.front.valid);
  stopped();
}

void checkEntry(const std::string &name) {
  frontCm = 21;
  tick();
  frontCm = 20;
  tick(180);
  assert(wall.phase == WallControl::Phase::Align);
  // 前距 200 mm，斜探头横向各 50 mm。约 5° 斜入时同一块板上的两段斜距。
  leftCm = 25.45f;
  rightCm = 31.68f;
  if (name == "entry_left") std::swap(leftCm, rightCm);
  if (name == "entry_open") rightCm = 0;
  if (name == "entry_inconsistent") {
    for (int i = 0; i < 3; ++i) tick(60);
    std::swap(leftCm, rightCm);
  }
  finishScan();
  const bool accepted = name == "entry_right" || name == "entry_left";
  const float expectedYaw = !accepted ? 0 : name == "entry_right" ? 5 : -5;
  assert(wall.alignmentValid == accepted);
  assert(std::fabs(wall.entryYaw - expectedYaw) < 0.25f);
  const float expected = -90 - expectedYaw;
  assert(std::fabs(gyro.targetAngle - expected) < 0.25f);
  for (int i = 0; i < 125 && stage == Stage::Turn; ++i) {
    rate(motorL ? -100 : 0);
    tick();
  }
  assert(turnCount == 1 && std::fabs(globalAngle - expected) <= 3);
  assert(stage == Stage::Corridor && wall.entryYaw == 0);
  leftCm = rightCm = 35.36f;
  approach();
  assert(gyro.targetAngle == -90);
}

// 用横向毫米设置模拟的 45° 斜距，每组走完一次前、左、前、右轮询。
void wallPair(int leftMm, int rightMm) {
  leftCm = leftMm ? (leftMm - RACE_LEFT_OFFSET_MM) / 7.071068f : 0;
  rightCm = rightMm ? (rightMm - RACE_RIGHT_OFFSET_MM) / 7.071068f : 0;
  for (int i = 0; i < 4; ++i) tick(RACE_PING_MS);
}

void checkWallSpeed(WallControl::Phase expected, int base, int direction) {
  assert(stage == Stage::Corridor && wall.phase == expected);
  assert(motorL + motorR == 2 * base);
  assert(motorL >= 0 && motorR >= 0);
  assert((motorL > motorR) - (motorL < motorR) == direction);
}

void scenario(const std::string &name) {
  if (name == "inverted") sign = 1;
  if (name == "wrap") clockMs = UINT32_MAX - 3500;
  if (name == "init_failure") {
    setup();
    for (int i = 0; i < 4; ++i) tick(50);
    locked();
    return;
  }
  if (name == "calibration_motion" || name == "calibration_abort") {
    Wire.registers[0x75] = 0x70;
    Wire.registers[0x3A] = 1;
    Wire.word(0x3F, 16384);
    setup();
    loop();
    assert(stage == Stage::Calibration);
    Serial.abortRun = name == "calibration_abort";
    rate(12);
    tick();
    locked();
    return;
  }
  boot();
  exitLine();
  using Phase = WallControl::Phase;
  if (name == "wall_levels") {
    const int target = RACE_HALF_LANE_MM;
    const int enter = RACE_WALL_SLOW_ENTER_MM;
    const int leave = RACE_WALL_SLOW_EXIT_MM;
    wallPair(target, 0);
    checkWallSpeed(Phase::Cruise, RACE_CRUISE_PWM, 0);
    wallPair(target - RACE_WALL_DEADBAND_MM, 0);
    checkWallSpeed(Phase::Cruise, RACE_CRUISE_PWM, 0);
    wallPair(target - enter + 1, 0);
    checkWallSpeed(Phase::Cruise, RACE_CRUISE_PWM, 1);
    wallPair(target - enter, 0);
    checkWallSpeed(Phase::SlowCorrect, RACE_WALL_SLOW_PWM, 1);
    wallPair(target - leave - 1, 0);
    checkWallSpeed(Phase::SlowCorrect, RACE_WALL_SLOW_PWM, 1);
    wallPair(target - leave, 0);
    checkWallSpeed(Phase::Cruise, RACE_CRUISE_PWM, 1);
    wallPair(0, target - enter);
    checkWallSpeed(Phase::SlowCorrect, RACE_WALL_SLOW_PWM, -1);
    wallPair(0, target + enter);
    checkWallSpeed(Phase::SlowCorrect, RACE_WALL_SLOW_PWM, 1);
    return;
  }
  if (name == "wall_opening") {
    // 左右相差 180 mm，近侧仍在中心线上。远侧不得把车拉向开口。
    wallPair(300, 480);
    assert(wall.left.valid && wall.right.valid);
    checkWallSpeed(Phase::Cruise, RACE_CRUISE_PWM, 0);
    wallPair(270, 480);
    checkWallSpeed(Phase::Cruise, RACE_CRUISE_PWM, 1);
    const int before = motorL;
    wallPair(270, 0);
    assert(wall.left.valid && !wall.right.valid && motorL == before);
    wallPair(0, 250);
    checkWallSpeed(Phase::SlowCorrect, RACE_WALL_SLOW_PWM, -1);
    wallPair(480, 300);
    checkWallSpeed(Phase::Cruise, RACE_CRUISE_PWM, 0);
    wallPair(0, 0);
    checkWallSpeed(Phase::Acquire, RACE_CRAWL_PWM, 0);
    return;
  }
  if (name == "wall_conflict") {
    wallPair(405, 410);
    assert(wall.left.valid && wall.right.valid);
    checkWallSpeed(Phase::SlowCorrect, RACE_WALL_SLOW_PWM, 0);
    wallPair(245, 250);
    assert(wall.left.valid && wall.right.valid);
    checkWallSpeed(Phase::SlowCorrect, RACE_WALL_SLOW_PWM, 0);
    wallPair(300, 300);
    checkWallSpeed(Phase::Cruise, RACE_CRUISE_PWM, 0);
    return;
  }
  if (name == "wall_approach") {
    wallPair(200, 0);
    checkWallSpeed(Phase::SlowCorrect, RACE_WALL_SLOW_PWM, 1);
    frontCm = 44;
    tick(RACE_PING_MS);
    checkWallSpeed(Phase::Approach, RACE_APPROACH_PWM, 1);
    frontCm = 33;
    tick(RACE_PING_MS);
    tick(RACE_PING_MS);
    checkWallSpeed(Phase::Approach, RACE_APPROACH_PWM, 0);
    frontCm = 21;
    tick(RACE_PING_MS);
    assert(wall.phase == Phase::Brake);
    stopped();
    return;
  }
  if (name == "full" || name == "wrap" || name == "inverted" ||
      name == "search_timeout" || name == "park_abort") {
    runRoute();
    const int reads = Wire.attempts;
    bits = LINE_ALL_BLACK;
    tick();
    tick(79);
    assert(stage == Stage::Search);
    bits = 0x1e;
    tick();
    if (name == "search_timeout") {
      tick(searchTimeoutMs);
      locked();
      return;
    }
    bits = LINE_ALL_BLACK;
    tick();
    tick(79);
    assert(stage == Stage::Search);
    tick(1);
    assert(stage == Stage::Enter && motorL == parkPwm && motorR == parkPwm);
    if (name == "park_abort") {
      Serial.abortRun = true;
      tick();
      locked();
      return;
    }
    tick(parkEnterMs - 1);
    assert(stage == Stage::Enter && motorL && motorR);
    tick(1);
    locked(Stage::Finished);
    assert(Wire.attempts == reads && turnCount == 8);
    return;
  }
  if (name.find("entry_") == 0) {
    checkEntry(name);
    return;
  }
  if (name == "long_corridor") {
    for (int i = 0; i < 400; ++i) tick(60);
    assert(stage == Stage::Corridor && motorL > 0 && motorR > 0);
    return;
  }
  if (name == "front_loss") {
    frontCm = 0;
    tick();
    assert(motorL == RACE_CRAWL_PWM && stage == Stage::Corridor);
    for (uint32_t t = 0; t < RACE_FRONT_LOST_MS; t += RACE_PING_MS) tick(RACE_PING_MS);
    locked();
    assert(Serial.lastMessage == "front lost");
    return;
  }
  if (name == "brake_gap") {
    frontCm = 22;
    tick();
    frontCm = 0;
    tick(120);
    frontCm = 20;
    tick(60);
    stopped();
    assert(stage == Stage::Corridor && wall.phase == WallControl::Phase::Brake);
    tick(59);
    assert(stage == Stage::Corridor);
    tick(1);
    finishScan();
    assert(turnCount == 0);
    stopped();
    return;
  }
  if (name == "side_loss") {
    leftCm = rightCm = 0;
    for (int i = 0; i < 22; ++i) tick(60);
    locked();
    return;
  }
  if (name == "steer") {
    leftCm = 25;
    rightCm = 45;
    tick();
    tick(60);
    assert(motorL > motorR);
    tick(60);
    tick(60);
    assert(motorL > motorR);
    leftCm = 100;
    tick(60);
    tick(60);
    assert(!wall.left.valid && motorL > motorR);
    rightCm = 25;
    tick(60);
    tick(60);
    assert(motorL < motorR);
    frontCm = 0;
    tick(60);
    assert(!wall.front.valid && motorL == RACE_CRAWL_PWM && motorR == RACE_CRAWL_PWM);
    frontCm = 80;
    tick(60);
    tick(60);
    assert(stage == Stage::Corridor && motorL < motorR);
    return;
  }
  if (name == "false_near" || name == "clearance") {
    frontCm = 22;
    tick();
    stopped();
    frontCm = name == "false_near" ? 85 : 12;
    tick(180);
    if (name == "clearance") {
      assert(stage == Stage::Corridor);
      stopped();
      tick(60);
      locked();
      assert(Serial.lastMessage == "turn clearance");
    }
    else {
      tick();
      assert(stage == Stage::Corridor && !turnCount && motorL > 0);
    }
    return;
  }
  if (name == "short_echo") {
    frontCm = 25.9f;
    tick();
    frontCm = 11.2f;
    tick(60);
    frontCm = 9;
    tick(60);
    stopped();
    tick(120);
    assert(stage == Stage::Corridor && wall.phase == WallControl::Phase::Brake);
    frontCm = 21;
    tick(60);
    tick(60);
    finishScan();
    assert(turnCount == 0);
    return;
  }
  if (name == "ping_abort") {
    abortOnPing = true;
    frontCm = 80;
    tick();
    locked();
    return;
  }
  approach();
  if (name == "slow_turn") {
    rate(-10);  // 转满 90° 需要约 9 s，旧版会在 2.5 s 退出。
    for (int i = 0; i < 900; ++i) {
      tick();
      assert(stage == Stage::Turn && motorL == -RACE_TURN_PWM && motorR == RACE_TURN_PWM);
    }
    tick();
    stopped();
    rate(0);
    for (int i = 0; i < 9; ++i) tick();
    assert(turnCount == 1 && stage == Stage::Corridor);
    return;
  }
  if (name == "stalled") {
    rate(-10);
    for (int i = 0; i < 102; ++i) tick();
    assert(std::fabs(gyro.localAngle + 10.15f) < 0.01f);
    for (int i = 0; i < 300; ++i) {
      rate(i % 2 ? 1 : -1);
      tick();
      assert(stage == Stage::Turn && motorL == -RACE_TURN_PWM);
    }
    assert(!turnCount && globalAngle == 0);
    Serial.abortRun = true;
    tick();
    locked();
    assert(Serial.lastMessage == "serial");
    return;
  }
  rate(-100);
  if (name == "recover_at_target") {
    for (int i = 0; i < 90; ++i) tick();
    assert(std::fabs(gyro.localAngle + 89.5f) < 0.01f && motorL == -RACE_TURN_PWM);
    Wire.timeoutOnRead = true;
    tick();
    stopped();
    Wire.timeoutOnRead = false;
    rate(0);
    tick();
    assert(std::fabs(gyro.localAngle + 90.5f) < 0.01f);
    stopped();
    for (int i = 0; i < 9; ++i) {
      tick();
      stopped();
    }
    assert(turnCount == 1 && stage == Stage::Corridor);
    return;
  }
  if (name == "coast" || name == "overshoot" || name == "reverse" ||
      name == "correct_abort" || name == "right_overshoot") {
    const bool reverse = name == "reverse", right = name == "right_overshoot";
    if (right) {
      // 独立检查镜像右转，模拟前 3 弯已完成。
      turnCount = 3;
      gyro.start(route[turnCount]);
      rate(0);
      tick();
    }
    const int dir = right ? 1 : -1;
    rate((reverse ? -dir : dir) * 100);
    const int steps = reverse ? 5 : name == "coast" ? 95 : 105;
    for (int i = 0; i < steps; ++i) {
      tick();
      if (i >= (reverse ? 3 : 90)) stopped();
    }
    rate(0);
    for (int i = 0; i < 8; ++i) {
      tick();
      stopped();
    }
    assert(turnCount == (right ? 3 : 0) && globalAngle == 0);
    tick();
    if (name == "correct_abort") {
      assert(gyro.correcting && motorL > 0);
      Serial.abortRun = true;
      tick();
      locked();
      assert(turnCount == 0 && globalAngle == 0);
      return;
    }
    checkCorrectedTurn(reverse ? dir : -dir, right ? 3 : 0);
    assert(std::fabs(globalAngle - gyro.localAngle) < 0.01f);
    frontCm = 85;
    leftCm = 25;
    tick();
    tick(60);
    assert(motorL > motorR && motorR > 0);
    return;
  }
  tick();
  const float before = gyro.localAngle;
  if (name == "recover" || name == "retry_abort" || name == "retry_failure") {
    Wire.shortRead = true;
    tick();
    assert(gyro.localAngle == before && gyro.warn == false);
    assert(Serial.lastMessage == "IMU interrupted, motors off");
    stopped();
    if (name == "retry_failure") {
      tick();
      tick();
      assert(stage == Stage::Turn);
      tick();
      locked();
    } else {
      Wire.shortRead = false;
      Serial.abortRun = name == "retry_abort";
      rate(-110);
      tick();
      stopped();
      if (name == "retry_abort") locked();
      else {
        assert(std::fabs((gyro.localAngle - before) + 2.1f) < 0.001f);
        tick();
        assert(std::fabs((gyro.localAngle - before) + 3.2f) < 0.001f && motorL < 0);
      }
    }
  } else if (name == "stale") {
    Wire.registers[0x3A] = 0;
    tick(40);
    stopped();
    Wire.registers[0x3A] = 1;
    tick();
    assert(gyro.localAngle == before);
    locked();
  } else {
    assert(false);
  }
  assert(turnCount == 0 && globalAngle == 0);
}
}

void motor_init() { motor_stop(); }
void motor_stop() { motorL = motorR = 0; }
void motor_drive(int l, int r) {
  assert(std::abs(l) <= 255 && std::abs(r) <= 255);
  motorL = l;
  motorR = r;
}
void line_follow_init() {}
uint8_t line_follow_read() { return bits; }
void sonar_init() {}
float sonar1_read_cm() {
  pings += 'F';
  if (abortOnPing) Serial.abortRun = true;
  return frontCm;
}
float sonar2_read_cm() { pings += 'L'; return leftCm; }
float sonar3_read_cm() { pings += 'R'; return rightCm; }

int main(int argc, char **argv) {
  assert(argc == 2);
  scenario(argv[1]);
  std::printf("PASS race %-15s turns=%u angle=%.2f\n", argv[1], unsigned(turnCount), globalAngle);
}
