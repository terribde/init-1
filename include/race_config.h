#pragma once
#include <stdint.h>

// 比赛调参入口。距离用 mm、时间用 ms、角度用度，探头位置和惯性参数请实测。
// 1. 通道速度与直行纠偏。左右轮 = 基础 PWM ± 限幅后的修正值。
#define RACE_CRAWL_PWM             65     // 刚出线、短时失去侧墙
#define RACE_CRUISE_PWM            200    // 一级：正常通道速度
#define RACE_WALL_SLOW_PWM         100    // 二级：大偏差时的基础速度
#define RACE_WALL_SLOW_ENTER_MM    40     // 参考墙到车身中心的距离偏离目标达到此值时减速
#define RACE_WALL_SLOW_EXIT_MM     30     // 偏差回到此值以内才恢复一级
#define RACE_APPROACH_PWM          75     // 接近木板速度
#define RACE_WALL_KP               2.20f  // 通道内仅对超出死区的偏差计算 PWM 修正
#define RACE_WALL_DEADBAND_MM      20     // 死区
#define RACE_WALL_MAX_TRIM         70     // 单轮最大修正
#define RACE_SLOW_MM               500    // 开始降速的正前距离
#define RACE_FRONT_ONLY_MM         350    // 进入此范围仅测正前方，暂停侧向纠偏

// 2. 车身与木板。制动前距 = 通道半宽 - 前探头前伸量 + 制动滑行距离。
#define RACE_HALF_LANE_MM          300    // 600 mm 通道的半宽
#define RACE_FRONT_OFFSET_MM       100    // 旋转中心到前探头
#define RACE_LEFT_OFFSET_MM        50     // 左斜探头到中线
#define RACE_RIGHT_OFFSET_MM       50     // 右斜探头到中线
#define RACE_COAST_MM              20     // 制动滑行距离
#define RACE_SWEEP_RADIUS_MM       180    // 旋转中心到最远车角
#define RACE_CLEARANCE_MM          20     // 转动余量
#define RACE_STOP_TOLERANCE_MM     50     // 停稳后中心到墙的允许偏差
#define RACE_BRAKE_SETTLE_MS       150    // 制动后等待时间

// 3. 转弯。单档原地转；停稳后按目标减实测的符号决定是否反向修正。
#define RACE_TURN_PWM              130    // 主转弯及纠正共用，1～255
#define RACE_TURN_DEG              90.0f  // 相邻通道的夹角
#define RACE_REVERSE_DEG           3.0f   // 从本次驱动最远进度反向退回超过此角度，停稳再重算
#define RACE_TURN_TOLERANCE_DEG    3.0f   // 停稳允许误差
#define RACE_CORRECT_LEAD_DEG      1.5f   // 仅修正动作提前停轮的角度，防来回摆动
#define RACE_STILL_DPS             5.0f   // 判定车身静止的最大角速度（度/秒）
#define RACE_STILL_MS              80     // 静止确认时间

// 4. 仅第一弯在停稳后估计车头相对前板法线的偏角。斜探头按左右 45° 安装。
#define RACE_ENTRY_ALIGN           1      // 1 开启，0 固定按 90° 转
#define RACE_SIDE_FORWARD_MM       RACE_FRONT_OFFSET_MM // 两个斜探头的前伸量，默认与正前探头齐平
#define RACE_ALIGN_MAX_DEG         8.0f   // 超出可信角度时退回标准转角
#define RACE_ALIGN_MATCH_DEG       3.0f   // 同组左右拟合角差和两组估计差的上限
#define RACE_ALIGN_DEADBAND_DEG    1.5f   // 小偏角不补偿

// 5. 传感器调度及失联保护。
#define RACE_PING_MS               60     // 两次超声波触发的最小间隔
#define RACE_FRONT_FRESH_MS        500    // 正前回波有效期
#define RACE_SIDE_FRESH_MS         500    // 侧向回波有效期
#define RACE_FRONT_LOST_MS         1000   // 前方失联
#define RACE_SIDES_LOST_MS         1200   // 双侧失联
#define RACE_SIDE_LIMIT_MM         500    // 过滤远处开口
#define RACE_OPENING_JUMP_MM       120    // 过滤横向距离突增
#define RACE_IMU_SAMPLE_MS         10     // 转弯和静止校准的采样周期
#define RACE_IMU_MAX_GAP_MS        50     // 相邻有效帧间隔上限
#define RACE_IMU_RETRIES           3      // 通信重试次数
#define RACE_IMU_RECOVERY_FRAMES   2      // 恢复所需连续有效帧数

namespace race {
constexpr int8_t route[] = {-1, -1, -1, +1, +1, -1, -1, +1};
constexpr uint8_t turns = sizeof(route) / sizeof(route[0]);
constexpr uint16_t whiteSlowMs = 100, whiteExitMs = 200, logMs = 100;
constexpr uint16_t calibrationMs = 2000, calibrationTimeoutMs = 6000, initRetryMs = 50;
constexpr int brakeMm = RACE_HALF_LANE_MM - RACE_FRONT_OFFSET_MM + RACE_COAST_MM;
static_assert(turns == 8, "Check route before racing");
static_assert(RACE_WALL_DEADBAND_MM <= RACE_WALL_SLOW_EXIT_MM &&
              RACE_WALL_SLOW_EXIT_MM < RACE_WALL_SLOW_ENTER_MM, "Check wall correction thresholds");
static_assert(RACE_APPROACH_PWM <= RACE_WALL_SLOW_PWM && RACE_WALL_SLOW_PWM < RACE_CRUISE_PWM &&
              RACE_CRUISE_PWM <= 255 && RACE_APPROACH_PWM > 0, "Check corridor speeds");
static_assert(brakeMm > 0 && brakeMm < RACE_FRONT_ONLY_MM && RACE_FRONT_ONLY_MM < RACE_SLOW_MM,
              "Check front thresholds");
static_assert(RACE_SWEEP_RADIUS_MM + RACE_CLEARANCE_MM < RACE_HALF_LANE_MM, "Insufficient turning space");
static_assert(RACE_TURN_PWM > 0 && RACE_TURN_PWM <= 255, "Check turn PWM");
static_assert(RACE_TURN_DEG > RACE_ALIGN_MAX_DEG && RACE_CORRECT_LEAD_DEG >= 0 &&
              RACE_CORRECT_LEAD_DEG < RACE_TURN_TOLERANCE_DEG, "Check turn correction");
static_assert(RACE_IMU_SAMPLE_MS > 0 && RACE_IMU_SAMPLE_MS < RACE_IMU_MAX_GAP_MS,
              "Check IMU sampling");

// 按停车区行驶纵深 350 mm、灰度板在车身几何中心前 100 mm 暂算。
// 需在 parkPwm 下重新测速度和滑行量。确认全黑期间也在前进。
constexpr int parkPwm = 65, padDepthMm = 350, grayOffsetMm = 100;
constexpr int parkSpeedMmS = 200, parkCoastMm = 20;
constexpr uint16_t blackMs = 80, searchTimeoutMs = 6000;
static_assert(parkSpeedMmS > 0, "Check parking speed");
constexpr long driveMs = (padDepthMm / 2L + grayOffsetMm - parkCoastMm) * 1000L
                         / parkSpeedMmS - blackMs;
constexpr uint32_t parkEnterMs = driveMs > 0 ? driveMs : 0;
}
