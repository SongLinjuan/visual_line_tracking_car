#ifndef _CAR_CONTROL_H_
#define _CAR_CONTROL_H_

#include "zf_common_headfile.h"

// Set to 1 only after confirming motor direction and servo center on a stand.
#define CAR_CONTROL_ENABLE_DEFAULT     (1)
// Normal line-following mode: 0. Set to 1 only for stand hardware self-test.
#define CAR_HARDWARE_TEST              (0)

// Pins for Seekfree STC32G144K246 motherboard.
#define CAR_SERVO_PWM                  (PWME_CH4P_PA6)
#define CAR_SERVO_FREQ                 (50)
#define CAR_SERVO_MID                  (56) //90//66//65//（1）69（2）58
#define CAR_REVERSE_SERVO_MID          (68)
#define CAR_SERVO_LEFT_MAX             (83) //115
#define CAR_SERVO_RIGHT_MAX            (45) //85//56//53
#define CAR_SERVO_DUTY(x)              ((float)PWM_DUTY_MAX / (1000.0 / (float)CAR_SERVO_FREQ) * (0.5 + (float)(x) / 90.0))

// P20 motor interface confirmed in line09 hardware test:
// channel 1: P5.0 DIR + P5.1 PWM -> right wheel
// channel 2: P5.2 DIR + P5.3 PWM -> left wheel
#define CAR_MOTOR_DIR_R                (IO_P50)
#define CAR_MOTOR_PWM_R                (PWMD_CH2_P51)
#define CAR_MOTOR_DIR_L                (IO_P52)
#define CAR_MOTOR_PWM_L                (PWMD_CH4_P53)
#define CAR_MOTOR_PWM_FREQ             (17000)

// 编码器配置 (正交编码器, 4倍频计数, 方向由A/B相位差硬件自动判断)
// 左轮编码器: A相=P40, B相=P42  右轮编码器: A相=P60, B相=P62
#define CAR_ENCODER_LEFT                (PWMC_ENCODER)
#define CAR_ENCODER_LEFT_PULSE          (PWMC_ENCODER_CH1P_P40)
#define CAR_ENCODER_LEFT_DIR            (PWMC_ENCODER_CH2P_P42)
#define CAR_ENCODER_RIGHT               (PWMA_ENCODER)
#define CAR_ENCODER_RIGHT_PULSE          (PWMA_ENCODER_CH1P_P60)
#define CAR_ENCODER_RIGHT_DIR           (PWMA_ENCODER_CH2P_P62)
#define CAR_ENCODER_SAMPLE_MS           (20)    // 编码器采样周期 ms
// 电机方向反转: 原LOW=前进导致车后退, 改为HIGH=前进
#define CAR_MOTOR_L_FORWARD_LEVEL      (GPIO_LOW)
#define CAR_MOTOR_R_FORWARD_LEVEL      (GPIO_LOW)
#define CAR_MOTOR_L_BACKWARD_LEVEL     (GPIO_HIGH)
#define CAR_MOTOR_R_BACKWARD_LEVEL     (GPIO_HIGH)

#define CAR_BASE_DUTY_LOW              (2400)//2100
#define CAR_TEST_DUTY                  (1000)
#define CAR_DUTY_MAX_LOW               (5000)   // 提高上限给PID留余量补偿左轮机械阻力 (原2200=22%, 现5000=50%)
#define CAR_LOST_HOLD_FRAMES           (6)      // Short lost-line bridge before stopping.
#define CAR_LOST_HOLD_DUTY             (1000)   // Low duty used during the lost-line bridge.
#define CAR_CURVE_SLOW_HOLD_FRAMES     (10)     // Keep low speed briefly after a large steering error.//12
#define CAR_CURVE_SLOW_HOLD_DUTY       (1750)   // Max duty during curve slow hold.//1600//1700
#define CAR_FAR_CURVE_SLOW_ERROR       (20)     // Slow down early when the far track error is large.//18
#define CAR_FAR_CURVE_SLOW_DUTY        (1800)   // Max duty when a far curve is detected.//1650//1750

// === 舵机PD参数 (运行时可调, 由上位机通道3/4/5控制) ===
// 默认值与原宏一致, 初次上电保持原行为
#define CAR_STEER_LIMIT_DEFAULT        (18)
#define CAR_STEER_DEADBAND             (0)
#define CAR_STEER_KP_DEFAULT           (0.19f)   //0.42;0.36；0.28；0.30;0.32;0.30;0.31
#define CAR_STEER_KD_DEFAULT           (0.9f)  //0.15;0.08；0.15；0.14；0.15；2.4；0.24;0.28;0.32;0.33
#define CAR_START_HOLD_FRAMES          (4)       // Keep motors off briefly after start while steering settles.
#define CAR_SERVO_SLEW_LIMIT           (0)       // Max servo command change per processed frame.

// === 速度PID参数 (运行时可调, 由上位机通道6/7/8控制) ===
// 编码器反馈闭环, 目标速度由循迹逻辑计算的 run_duty 折算得到
// 注意: 默认全部为0, 等于关闭速度PID, 回到开环控制.
// 待编码器方向/标定确认后, 通过上位机通道6/7/8在线启用, 或改回非0默认值固化.
// 左右轮独立PID默认值 (通道6/7/8=左轮, 9/10/11=右轮)
#define CAR_SPEED_KP_LEFT_DEFAULT      (0.0f)
#define CAR_SPEED_KI_LEFT_DEFAULT      (0.0f)
#define CAR_SPEED_KD_LEFT_DEFAULT      (0.0f)
#define CAR_SPEED_KP_RIGHT_DEFAULT     (0.0f)
#define CAR_SPEED_KI_RIGHT_DEFAULT     (0.0f)
#define CAR_SPEED_KD_RIGHT_DEFAULT     (0.0f)
#define CAR_SPEED_I_LIMIT              (800)    // 积分项限幅, 防积分饱和
#define CAR_SPEED_TARGET_SCALE         (3.06f)  // 目标脉冲 = run_duty / SCALE (实测: duty=1600, count≈523)
// 注意: CAR_TRACK_CONF_MIN/CAR_MOTOR_CONF_MIN 设为0 = 永不因置信度停车 (架空测试用, 测完改回20/60)
#define CAR_TRACK_CONF_MIN             (0)
#define CAR_MOTOR_CONF_MIN             (0)
#define CAR_ERROR_ROW_TOP              (70)
#define CAR_ERROR_ROW_BOTTOM           (105)
#define CAR_ERROR_FAR_ROW_TOP          (36)//55//50//48//44//42//34
#define CAR_ERROR_FAR_ROW_BOTTOM       (46)//80//75//73//69//67//44
#define CAR_ERROR_NEAR_ROW_TOP         (50)
#define CAR_ERROR_NEAR_ROW_BOTTOM      (60)
#define CAR_TARGET_PROTECT_ROW_TOP     (40)
#define CAR_TARGET_PROTECT_ROW_BOTTOM  (72)
#define CAR_ERROR_FAR_WEIGHT           (8)//8.5
#define CAR_ERROR_NEAR_WEIGHT          (2)//1.5
#define CAR_ERROR_DISAGREE_LIMIT       (28)//25
#define CAR_ERROR_SLEW_LIMIT           (15)      // Max visual_error change per processed frame.

// Enable inside-wheel reduction only during sustained large turns.
// 注意: CAR_DIFF_ENTER_ERROR 设为9999 = 禁用差速 (架空测试用, 测完改回25)
#define CAR_DIFF_ENTER_ERROR           (22)
#define CAR_DIFF_EXIT_ERROR            (18)
#define CAR_DIFF_ENTER_STEER           (10)
#define CAR_DIFF_EXIT_STEER            (7)
#define CAR_DIFF_STABLE_FRAMES         (3)
#define CAR_DIFF_INNER_PERCENT         (90)

// Target distance speed control. Positive Y error drives forward, negative drives backward.
#define CAR_TARGET_Y_DEADBAND           (4)
#define CAR_TARGET_Y_KP                 (45)
#define CAR_TARGET_FORWARD_DUTY_MIN     (900)
#define CAR_TARGET_FORWARD_DUTY_MAX     (1300)
#define CAR_TARGET_REVERSE_DUTY_MIN     (700)
#define CAR_TARGET_REVERSE_DUTY_MAX     (900)
#define CAR_TARGET_SEARCH_REVERSE_DUTY  (1400)

extern int16 car_visual_error;
extern int16 car_steer_angle;
extern uint8 car_run_enable;

// === 运行时可调参数 (上位机通道3-8控制) ===
// 舵机PD (通道3/4/5)
extern float car_steer_kp;
extern float car_steer_kd;
extern int16 car_steer_limit;
// 速度PID (通道6/7/8=左轮, 9/10/11=右轮)
extern float car_speed_kp_left;
extern float car_speed_ki_left;
extern float car_speed_kd_left;
extern float car_speed_kp_right;
extern float car_speed_ki_right;
extern float car_speed_kd_right;

void car_control_init(void);
void car_control_set_enable(uint8 enable);
void car_control_stop(void);
void car_control_update(void);
void car_target_reverse_begin(void);
void car_target_reverse_update(void);
void car_target_reverse_stop(void);
void car_target_speed_update(int16 y_error);
void car_target_speed_stop(void);
void car_target_speed_reset(void);
int32 car_get_motor_duty(void);
int16 car_get_steer_offset(void);
int32 car_get_run_duty(void);
int32 car_get_left_duty(void);
int32 car_get_right_duty(void);
uint8 car_get_differential_active(void);
int16 car_get_encoder_left(void);
int16 car_get_encoder_right(void);
uint32 car_get_encoder_pit_ticks(void);
void car_encoder_sample(void);

// === 速度PID相关接口 ===
int16 car_get_speed_target(void);     // 当前目标脉冲(20ms内)
int16 car_get_speed_actual(void);     // 当前实际脉冲(左右平均)
int32 car_get_speed_pid_out(void);    // PID输出(=实际下发给电机的duty)
int32 car_get_speed_i_term(void);     // 积分项(用于观察积分饱和)
void  car_speed_pid_reset(void);      // 复位积分项(停车/模式切换时调用)
void  car_control_params_reset(void); // 重置所有可调参数为默认值

#endif















