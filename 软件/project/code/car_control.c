#include "car_control.h"
#include "image.h"
#include "photo_target.h"

int16 car_visual_error = 0;
int16 car_steer_angle = CAR_SERVO_MID;
uint8 car_run_enable = CAR_CONTROL_ENABLE_DEFAULT;

// === 运行时可调参数 (初值=原宏的默认值, 由上位机通道3-8在线修改) ===
// 舵机PD (通道3/4/5)
float  car_steer_kp    = CAR_STEER_KP_DEFAULT;
float  car_steer_kd    = CAR_STEER_KD_DEFAULT;
int16  car_steer_limit = CAR_STEER_LIMIT_DEFAULT;
// 左右轮独立PID参数 (通道6/7/8=左轮, 9/10/11=右轮)
float  car_speed_kp_left   = CAR_SPEED_KP_LEFT_DEFAULT;
float  car_speed_ki_left   = CAR_SPEED_KI_LEFT_DEFAULT;
float  car_speed_kd_left   = CAR_SPEED_KD_LEFT_DEFAULT;
float  car_speed_kp_right  = CAR_SPEED_KP_RIGHT_DEFAULT;
float  car_speed_ki_right  = CAR_SPEED_KI_RIGHT_DEFAULT;
float  car_speed_kd_right  = CAR_SPEED_KD_RIGHT_DEFAULT;

static int16 last_error = 0;
static int32 target_motor_duty = 0;
static uint8 differential_active = 0;
static uint8 differential_enter_frames = 0;
static uint8 differential_exit_frames = 0;
static uint8 lost_hold_frames = 0;
static uint8 start_hold_frames = 0;
static uint8 curve_slow_hold_frames = 0;
static int16 servo_output_angle = CAR_SERVO_MID;
// 遥测暴露用: 记录最近一次控制输出的实际值
static int16 last_steer_offset = 0;
static int32 last_run_duty = 0;
static int32 last_left_duty = 0;
static int32 last_right_duty = 0;
// 编码器: 每个采样周期内的脉冲计数(带方向)
static volatile int16 encoder_left_count = 0;
static volatile int16 encoder_right_count = 0;
static volatile uint32 encoder_read_ticks = 0;  // 调试: 编码器读取次数

// 速度PID内部状态
static int16 speed_target = 0;     // 目标脉冲(20ms内)
static int16 speed_actual = 0;     // 实际脉冲(左右平均, 遥测显示用)
static int32 speed_pid_out = 0;    // PID输出(左右平均, 遥测显示用)
static int32 speed_i_term = 0;     // 积分累计(保留用于兼容, 不再使用)
static int16 speed_last_error = 0; // 上次误差(保留用于兼容, 不再使用)
// 左右轮独立PID状态
static int32 speed_i_term_left = 0;
static int32 speed_i_term_right = 0;
static int16 speed_last_error_left = 0;
static int16 speed_last_error_right = 0;
static int32 speed_pid_out_left = 0;
static int32 speed_pid_out_right = 0;

static int16 limit_int16_local(int16 value, int16 min, int16 max)
{
    if(value < min)
    {
        return min;
    }
    if(value > max)
    {
        return max;
    }
    return value;
}

static int32 limit_int32_local(int32 value, int32 min, int32 max)
{
    if(value < min)
    {
        return min;
    }
    if(value > max)
    {
        return max;
    }
    return value;
}

static void car_servo_set(int16 angle)
{
    int16 max_step;

    angle = limit_int16_local(angle, CAR_SERVO_RIGHT_MAX, CAR_SERVO_LEFT_MAX);
    max_step = CAR_SERVO_SLEW_LIMIT;
    if(max_step > 0)
    {
        if(angle > (int16)(servo_output_angle + max_step))
        {
            angle = (int16)(servo_output_angle + max_step);
        }
        else if(angle < (int16)(servo_output_angle - max_step))
        {
            angle = (int16)(servo_output_angle - max_step);
        }
    }
    servo_output_angle = angle;
    car_steer_angle = angle;
    pwm_set_duty(CAR_SERVO_PWM, (uint32)CAR_SERVO_DUTY(angle));
}

static void car_motor_set(int32 left_duty, int32 right_duty)
{
    left_duty = limit_int32_local(left_duty, -CAR_DUTY_MAX_LOW, CAR_DUTY_MAX_LOW);
    right_duty = limit_int32_local(right_duty, -CAR_DUTY_MAX_LOW, CAR_DUTY_MAX_LOW);

    if(left_duty >= 0)
    {
        gpio_set_level(CAR_MOTOR_DIR_L, CAR_MOTOR_L_FORWARD_LEVEL);
        pwm_set_duty(CAR_MOTOR_PWM_L, (uint32)left_duty);
    }
    else
    {
        gpio_set_level(CAR_MOTOR_DIR_L, CAR_MOTOR_L_BACKWARD_LEVEL);
        pwm_set_duty(CAR_MOTOR_PWM_L, (uint32)(-left_duty));
    }

    if(right_duty >= 0)
    {
        gpio_set_level(CAR_MOTOR_DIR_R, CAR_MOTOR_R_FORWARD_LEVEL);
        pwm_set_duty(CAR_MOTOR_PWM_R, (uint32)right_duty);
    }
    else
    {
        gpio_set_level(CAR_MOTOR_DIR_R, CAR_MOTOR_R_BACKWARD_LEVEL);
        pwm_set_duty(CAR_MOTOR_PWM_R, (uint32)(-right_duty));
    }
}

static void car_differential_reset(void)
{
    differential_active = 0;
    differential_enter_frames = 0;
    differential_exit_frames = 0;
}

static void car_differential_update(int16 abs_error, int16 abs_steer)
{
    if(!differential_active)
    {
        differential_exit_frames = 0;
        if((abs_error >= CAR_DIFF_ENTER_ERROR) && (abs_steer >= CAR_DIFF_ENTER_STEER))
        {
            if(differential_enter_frames < CAR_DIFF_STABLE_FRAMES)
            {
                differential_enter_frames++;
            }
            if(differential_enter_frames >= CAR_DIFF_STABLE_FRAMES)
            {
                differential_active = 1;
                differential_enter_frames = 0;
            }
        }
        else
        {
            differential_enter_frames = 0;
        }
    }
    else
    {
        differential_enter_frames = 0;
        if((abs_error <= CAR_DIFF_EXIT_ERROR) || (abs_steer <= CAR_DIFF_EXIT_STEER))
        {
            if(differential_exit_frames < CAR_DIFF_STABLE_FRAMES)
            {
                differential_exit_frames++;
            }
            if(differential_exit_frames >= CAR_DIFF_STABLE_FRAMES)
            {
                differential_active = 0;
                differential_exit_frames = 0;
            }
        }
        else
        {
            differential_exit_frames = 0;
        }
    }
}

// 编码器周期采样回调 (在主循环中调用, 不依赖 PIT 中断)
void car_encoder_sample(void)
{
    encoder_read_ticks++;
    // 左编码器取反: 使前进时左右编码器同号(都为正)
    // 电机方向反转后, 编码器原始读数符号也跟着变, 同步反转软件取反方向
    encoder_left_count  =  encoder_get_count(CAR_ENCODER_LEFT);
    encoder_right_count = -encoder_get_count(CAR_ENCODER_RIGHT);
    encoder_clear_count(CAR_ENCODER_LEFT);
    encoder_clear_count(CAR_ENCODER_RIGHT);
}

void car_control_init(void)
{
    gpio_init(CAR_MOTOR_DIR_L, GPO, CAR_MOTOR_L_FORWARD_LEVEL, GPO_PUSH_PULL);
    gpio_init(CAR_MOTOR_DIR_R, GPO, CAR_MOTOR_R_FORWARD_LEVEL, GPO_PUSH_PULL);

    pwm_init(CAR_SERVO_PWM, CAR_SERVO_FREQ, (uint32)CAR_SERVO_DUTY(CAR_SERVO_MID));
    pwm_init(CAR_MOTOR_PWM_L, CAR_MOTOR_PWM_FREQ, 0);
    pwm_init(CAR_MOTOR_PWM_R, CAR_MOTOR_PWM_FREQ, 0);

    // 初始化编码器 (正交编码器模式, 4倍频计数, A/B相位差自动判方向)
    encoder_quad_init(CAR_ENCODER_LEFT,  CAR_ENCODER_LEFT_PULSE,  CAR_ENCODER_LEFT_DIR);
    encoder_quad_init(CAR_ENCODER_RIGHT, CAR_ENCODER_RIGHT_PULSE, CAR_ENCODER_RIGHT_DIR);

    car_control_stop();
}

void car_control_set_enable(uint8 enable)
{
    uint8 previous_enable;

    previous_enable = car_run_enable;
    car_run_enable = enable;
    if(car_run_enable && !previous_enable)
    {
        start_hold_frames = CAR_START_HOLD_FRAMES;
        last_error = 0;
        lost_hold_frames = 0;
        curve_slow_hold_frames = 0;
        car_differential_reset();
        car_speed_pid_reset();
        car_motor_set(0, 0);
        last_left_duty = 0;
        last_right_duty = 0;
    }
    if(!car_run_enable)
    {
        car_control_stop();
    }
}

void car_control_stop(void)
{
    last_error = 0;
    car_visual_error = 0;
    target_motor_duty = 0;
    lost_hold_frames = 0;
    start_hold_frames = 0;
    curve_slow_hold_frames = 0;
    car_differential_reset();
    // 速度PID复位 (左右轮独立)
    speed_target = 0;
    speed_pid_out = 0;
    speed_i_term = 0;
    speed_last_error = 0;
    speed_i_term_left = 0;
    speed_i_term_right = 0;
    speed_last_error_left = 0;
    speed_last_error_right = 0;
    speed_pid_out_left = 0;
    speed_pid_out_right = 0;
    car_motor_set(0, 0);
    servo_output_angle = CAR_SERVO_MID;
    car_servo_set(CAR_SERVO_MID);
}

void car_target_speed_update(int16 y_error)
{
    int32 duty;

    if(y_error > CAR_TARGET_Y_DEADBAND)
    {
        duty = (int32)CAR_TARGET_Y_KP * y_error;
        duty = limit_int32_local(duty, CAR_TARGET_FORWARD_DUTY_MIN, CAR_TARGET_FORWARD_DUTY_MAX);
    }
    else if(y_error < -CAR_TARGET_Y_DEADBAND)
    {
        duty = (int32)CAR_TARGET_Y_KP * (-y_error);
        duty = limit_int32_local(duty, CAR_TARGET_REVERSE_DUTY_MIN, CAR_TARGET_REVERSE_DUTY_MAX);
        duty = -duty;
    }
    else
    {
        duty = 0;
    }

    target_motor_duty = duty;
    car_motor_set(target_motor_duty, target_motor_duty);
}

void car_target_speed_stop(void)
{
    target_motor_duty = 0;
    car_motor_set(0, 0);
}

void car_target_reverse_begin(void)
{
    target_motor_duty = 0;
    car_motor_set(0, 0);
    car_servo_set(CAR_REVERSE_SERVO_MID);
}

void car_target_reverse_update(void)
{
    target_motor_duty = -CAR_TARGET_SEARCH_REVERSE_DUTY;
    car_servo_set(CAR_REVERSE_SERVO_MID);
    car_motor_set(target_motor_duty, target_motor_duty);
}

void car_target_reverse_stop(void)
{
    target_motor_duty = 0;
    car_motor_set(0, 0);
    car_servo_set(CAR_REVERSE_SERVO_MID);
}

void car_target_speed_reset(void)
{
    target_motor_duty = 0;
}

int32 car_get_motor_duty(void)
{
    return target_motor_duty;
}

int16 car_get_steer_offset(void)
{
    return last_steer_offset;
}

int32 car_get_run_duty(void)
{
    return last_run_duty;
}

int32 car_get_left_duty(void)
{
    return last_left_duty;
}

int32 car_get_right_duty(void)
{
    return last_right_duty;
}

uint8 car_get_differential_active(void)
{
    return differential_active;
}

int16 car_get_encoder_left(void)
{
    return encoder_left_count;
}

int16 car_get_encoder_right(void)
{
    return encoder_right_count;
}

uint32 car_get_encoder_pit_ticks(void)
{
    return encoder_read_ticks;
}

// === 速度PID相关接口 ===
int16 car_get_speed_target(void)
{
    return speed_target;
}

int16 car_get_speed_actual(void)
{
    return speed_actual;
}

int32 car_get_speed_pid_out(void)
{
    return speed_pid_out;
}

int32 car_get_speed_i_term(void)
{
    return speed_i_term;
}

void car_speed_pid_reset(void)
{
    speed_i_term = 0;
    speed_last_error = 0;
    speed_pid_out = 0;
    speed_i_term_left = 0;
    speed_i_term_right = 0;
    speed_last_error_left = 0;
    speed_last_error_right = 0;
    speed_pid_out_left = 0;
    speed_pid_out_right = 0;
}

void car_control_params_reset(void)
{
    car_steer_kp    = CAR_STEER_KP_DEFAULT;
    car_steer_kd    = CAR_STEER_KD_DEFAULT;
    car_steer_limit = CAR_STEER_LIMIT_DEFAULT;
    car_speed_kp_left   = CAR_SPEED_KP_LEFT_DEFAULT;
    car_speed_ki_left   = CAR_SPEED_KI_LEFT_DEFAULT;
    car_speed_kd_left   = CAR_SPEED_KD_LEFT_DEFAULT;
    car_speed_kp_right  = CAR_SPEED_KP_RIGHT_DEFAULT;
    car_speed_ki_right  = CAR_SPEED_KI_RIGHT_DEFAULT;
    car_speed_kd_right  = CAR_SPEED_KD_RIGHT_DEFAULT;
}

void car_control_update(void)
{
    int16 steer_offset;
    int16 error_delta;
    int16 abs_error;
    int16 abs_far_error;
    int16 abs_steer;
    int16 far_error = 0;
    int16 near_error = 0;
    int16 raw_visual_error;
    int32 run_duty;
    int32 left_duty;
    int32 right_duty;
#if CAR_HARDWARE_TEST
    // 速度PID测试模式 (架空用, 不依赖赛道)
    // 通道1启动/停止, 通道6/7/8控制速度PID的KP/KI/KD
    // PID全0时为开环: motor按CAR_BASE_DUTY_LOW运行 (用于标定CAR_SPEED_TARGET_SCALE)
    // PID非0时为闭环: PID调节使实际count逼近期望count
    if(!car_run_enable)
    {
        car_control_stop();
        speed_i_term     = 0;
        speed_last_error = 0;
        speed_i_term_left = 0;
        speed_i_term_right = 0;
        speed_last_error_left = 0;
        speed_last_error_right = 0;
        last_left_duty   = 0;
        last_right_duty  = 0;
        return;
    }

    car_servo_set(CAR_SERVO_MID);

    {
        int32 speed_err_left;
        int32 speed_err_right;
        int32 speed_derr_left;
        int32 speed_derr_right;
        int32 pid_out_left;
        int32 pid_out_right;
        int32 run_duty = CAR_BASE_DUTY_LOW;

        speed_target = (int16)(run_duty / CAR_SPEED_TARGET_SCALE);
        speed_actual = (int16)(((int32)encoder_left_count + (int32)encoder_right_count) / 2);

        // 左轮PID
        speed_err_left = (int32)speed_target - (int32)encoder_left_count;
        speed_derr_left = speed_err_left - (int32)speed_last_error_left;
        speed_last_error_left = (int16)speed_err_left;
        speed_i_term_left += speed_err_left;
        speed_i_term_left = limit_int32_local(speed_i_term_left, -CAR_SPEED_I_LIMIT, CAR_SPEED_I_LIMIT);
        pid_out_left = (int32)(car_speed_kp_left * speed_err_left
                             + car_speed_ki_left * speed_i_term_left
                             + car_speed_kd_left * speed_derr_left);
        speed_pid_out_left = run_duty + pid_out_left;
        speed_pid_out_left = limit_int32_local(speed_pid_out_left, 0, CAR_DUTY_MAX_LOW);

        // 右轮PID
        speed_err_right = (int32)speed_target - (int32)encoder_right_count;
        speed_derr_right = speed_err_right - (int32)speed_last_error_right;
        speed_last_error_right = (int16)speed_err_right;
        speed_i_term_right += speed_err_right;
        speed_i_term_right = limit_int32_local(speed_i_term_right, -CAR_SPEED_I_LIMIT, CAR_SPEED_I_LIMIT);
        pid_out_right = (int32)(car_speed_kp_right * speed_err_right
                              + car_speed_ki_right * speed_i_term_right
                              + car_speed_kd_right * speed_derr_right);
        speed_pid_out_right = run_duty + pid_out_right;
        speed_pid_out_right = limit_int32_local(speed_pid_out_right, 0, CAR_DUTY_MAX_LOW);

        car_motor_set(speed_pid_out_left, speed_pid_out_right);
        last_left_duty  = speed_pid_out_left;
        last_right_duty = speed_pid_out_right;
        // 遥测用平均
        speed_pid_out = (speed_pid_out_left + speed_pid_out_right) / 2;
    }
    return;
#endif

    if(!car_run_enable)
    {
        car_control_stop();
        return;
    }

#if CAR_TRACK_CONF_MIN > 0
    if((image_get_track_state() == TRACK_STATE_LOST)
    && (image_get_confidence() < CAR_TRACK_CONF_MIN))
    {
        car_control_stop();
        return;
    }
#endif

    if(photo_target_candidate || photo_target_valid)
    {
        raw_visual_error = image_get_error_average(CAR_TARGET_PROTECT_ROW_TOP, CAR_TARGET_PROTECT_ROW_BOTTOM);
    }
    else
    {
        far_error = image_get_error_average(CAR_ERROR_FAR_ROW_TOP, CAR_ERROR_FAR_ROW_BOTTOM);
        near_error = image_get_error_average(CAR_ERROR_NEAR_ROW_TOP, CAR_ERROR_NEAR_ROW_BOTTOM);
        if(limit_int16_local(far_error - near_error, -CAR_ERROR_DISAGREE_LIMIT, CAR_ERROR_DISAGREE_LIMIT) != (far_error - near_error))
        {
            raw_visual_error = far_error;
        }
        else
        {
            raw_visual_error = (int16)((far_error * CAR_ERROR_FAR_WEIGHT + near_error * CAR_ERROR_NEAR_WEIGHT)
                / (CAR_ERROR_FAR_WEIGHT + CAR_ERROR_NEAR_WEIGHT));
        }
    }

#if CAR_ERROR_SLEW_LIMIT > 0
    if(raw_visual_error > (int16)(car_visual_error + CAR_ERROR_SLEW_LIMIT))
    {
        car_visual_error = (int16)(car_visual_error + CAR_ERROR_SLEW_LIMIT);
    }
    else if(raw_visual_error < (int16)(car_visual_error - CAR_ERROR_SLEW_LIMIT))
    {
        car_visual_error = (int16)(car_visual_error - CAR_ERROR_SLEW_LIMIT);
    }
    else
    {
        car_visual_error = raw_visual_error;
    }
#else
    car_visual_error = raw_visual_error;
#endif

    abs_error = car_visual_error;
    if(abs_error < 0)
    {
        abs_error = -abs_error;
    }
    abs_far_error = far_error;
    if(abs_far_error < 0)
    {
        abs_far_error = -abs_far_error;
    }

    if(abs_error <= CAR_STEER_DEADBAND)
    {
        steer_offset = 0;
        last_error = car_visual_error;
    }
    else
    {
        error_delta = car_visual_error - last_error;
        last_error = car_visual_error;
        // 使用运行时可调变量 (上位机通道3/4/5)
        steer_offset = (int16)(car_steer_kp * car_visual_error + car_steer_kd * error_delta);

        if(car_visual_error > 0)
        {
            steer_offset = limit_int16_local(steer_offset, 1, car_steer_limit);
        }
        else
        {
            steer_offset = limit_int16_local(steer_offset, -car_steer_limit, -1);
        }
    }

    run_duty = CAR_BASE_DUTY_LOW;
    if(abs_error > 45)
    {
        run_duty -= 650;
    }
    else if(abs_error > 35)
    {
        run_duty -= 500;//500
    }
    else if(abs_error > 22)
    {
        run_duty -= 250;//250
    }
    if((abs_far_error > CAR_FAR_CURVE_SLOW_ERROR) && (run_duty > CAR_FAR_CURVE_SLOW_DUTY))
    {
        run_duty = CAR_FAR_CURVE_SLOW_DUTY;
    }
    if(abs_error > 45)
    {
        curve_slow_hold_frames = CAR_CURVE_SLOW_HOLD_FRAMES;
    }
    else if(curve_slow_hold_frames > 0)
    {
        curve_slow_hold_frames--;
    }
    if((curve_slow_hold_frames > 0) && (run_duty > CAR_CURVE_SLOW_HOLD_DUTY))
    {
        run_duty = CAR_CURVE_SLOW_HOLD_DUTY;
    }
    run_duty = limit_int32_local(run_duty, 900, CAR_DUTY_MAX_LOW);

    car_servo_set(CAR_SERVO_MID - steer_offset);
    last_steer_offset = steer_offset;
    last_run_duty = run_duty;

    if(start_hold_frames > 0)
    {
        start_hold_frames--;
        car_differential_reset();
        speed_i_term = 0;
        speed_last_error = 0;
        speed_i_term_left = 0;
        speed_i_term_right = 0;
        speed_last_error_left = 0;
        speed_last_error_right = 0;
        car_motor_set(0, 0);
        last_left_duty = 0;
        last_right_duty = 0;
        return;
    }

    if((image_get_track_state() == TRACK_STATE_NORMAL)
#if CAR_MOTOR_CONF_MIN > 0
    && (image_get_confidence() >= CAR_MOTOR_CONF_MIN)
#endif
    )
    {
        lost_hold_frames = 0;
        abs_steer = steer_offset;
        if(abs_steer < 0)
        {
            abs_steer = -abs_steer;
        }
        car_differential_update(abs_error, abs_steer);

        // === 速度PID闭环 (左右轮独立, 基于编码器反馈) ===
        // 每个轮子各自PID, 自动补偿机械差异
        {
            int32 speed_err_left;
            int32 speed_err_right;
            int32 speed_derr_left;
            int32 speed_derr_right;
            int32 pid_out_left;
            int32 pid_out_right;

            speed_target = (int16)(run_duty / CAR_SPEED_TARGET_SCALE);
            speed_actual = (int16)(((int32)encoder_left_count + (int32)encoder_right_count) / 2);

            // 左轮PID
            speed_err_left = (int32)speed_target - (int32)encoder_left_count;
            speed_derr_left = speed_err_left - (int32)speed_last_error_left;
            speed_last_error_left = (int16)speed_err_left;
            speed_i_term_left += speed_err_left;
            speed_i_term_left = limit_int32_local(speed_i_term_left, -CAR_SPEED_I_LIMIT, CAR_SPEED_I_LIMIT);
            pid_out_left = (int32)(car_speed_kp_left * speed_err_left
                                 + car_speed_ki_left * speed_i_term_left
                                 + car_speed_kd_left * speed_derr_left);
            speed_pid_out_left = run_duty + pid_out_left;
            speed_pid_out_left = limit_int32_local(speed_pid_out_left, 0, CAR_DUTY_MAX_LOW);

            // 右轮PID
            speed_err_right = (int32)speed_target - (int32)encoder_right_count;
            speed_derr_right = speed_err_right - (int32)speed_last_error_right;
            speed_last_error_right = (int16)speed_err_right;
            speed_i_term_right += speed_err_right;
            speed_i_term_right = limit_int32_local(speed_i_term_right, -CAR_SPEED_I_LIMIT, CAR_SPEED_I_LIMIT);
            pid_out_right = (int32)(car_speed_kp_right * speed_err_right
                                  + car_speed_ki_right * speed_i_term_right
                                  + car_speed_kd_right * speed_derr_right);
            speed_pid_out_right = run_duty + pid_out_right;
            speed_pid_out_right = limit_int32_local(speed_pid_out_right, 0, CAR_DUTY_MAX_LOW);

            // 遥测用平均
            speed_pid_out = (speed_pid_out_left + speed_pid_out_right) / 2;
        }

        left_duty = speed_pid_out_left;
        right_duty = speed_pid_out_right;
        if(differential_active)
        {
            if(car_visual_error > 0)
            {
                right_duty = speed_pid_out_right * CAR_DIFF_INNER_PERCENT / 100;
            }
            else if(car_visual_error < 0)
            {
                left_duty = speed_pid_out_left * CAR_DIFF_INNER_PERCENT / 100;
            }
        }
        car_motor_set(left_duty, right_duty);
        last_left_duty = left_duty;
        last_right_duty = right_duty;
    }
    else
    {
        car_differential_reset();
        if(lost_hold_frames < CAR_LOST_HOLD_FRAMES)
        {
            lost_hold_frames++;
            car_servo_set(CAR_SERVO_MID - last_steer_offset);
            car_motor_set(CAR_LOST_HOLD_DUTY, CAR_LOST_HOLD_DUTY);
            last_left_duty = CAR_LOST_HOLD_DUTY;
            last_right_duty = CAR_LOST_HOLD_DUTY;
            return;
        }

        // 失线/低置信度时复位PID积分 (左右轮独立)
        speed_i_term = 0;
        speed_last_error = 0;
        speed_i_term_left = 0;
        speed_i_term_right = 0;
        speed_last_error_left = 0;
        speed_last_error_right = 0;
        car_motor_set(0, 0);
        last_left_duty = 0;
        last_right_duty = 0;
    }
}






