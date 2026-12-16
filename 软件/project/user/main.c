#include "zf_common_headfile.h"
#include "image.h"
#include "car_control.h"
#include "laser_mark.h"
#include "photo_target.h"

#define WIFI_SSID_TEST          "OPPO Reno14 Pro 7976"
#define WIFI_PASSWORD_TEST      "khxk8958"

// 0: competition mode, run line-following without WiFi assistant.
// 1: debug mode, try WiFi assistant with bounded retries and keep running if it fails.
#define CAR_ASSISTANT_ENABLE    (0)//1���ϵ��������WiFi���֣�ʧ�ܺ�������У�0���ϵ������WiFi���֣�ֱ������ѭ��

// Set to 1 only for a short bench test. It fires once after stable camera frames.
#define LASER_MARK_TEST_ENABLE  (0)//0�������ϵ缤�����

// 0: verify target detection with buzzer only. 1: fire laser when target is detected.
#define PHOTO_TARGET_LASER_ENABLE (0)//1���ϵ����ļ�����

// 0: ignore circular photo target detection and run line-following only.
// 1: enable target approach/hold/reverse state machine.
#define PHOTO_TARGET_CONTROL_ENABLE (0)

#define TARGET_STOP_STABLE_FRAMES    (2)
#define TARGET_HOLD_TIME_MS          (1000)
#define TARGET_COOLDOWN_CLEAR_FRAMES (8)
#define TARGET_REVERSE_PAUSE_MS      (100)
#define TARGET_REVERSE_SEARCH_MS     (700)
#define TARGET_REVERSE_OBSERVE_MS    (500)
// 1: AI dataset mode. Send image, boundaries and telemetry for every processed frame.
// 0: normal debug mode. Keep the original sparse transmission rate.
#define AI_DATA_COLLECTION_ENABLE    (0)
// 1: Replace part of the AI telemetry with timing diagnostics.
// Turn this back to 0 after the frame-stall issue is located.
#define AI_TIMING_DIAG_ENABLE        (0)

#if AI_DATA_COLLECTION_ENABLE
#define ASSISTANT_SEND_DIV           (1)
#define ASSISTANT_TELEMETRY_DIV      (1)
#define ASSISTANT_ANALYSIS_DIV       (10)
#define ASSISTANT_TELEMETRY_CHANNELS (8)
#else
#define ASSISTANT_SEND_DIV           (15)
#define ASSISTANT_TELEMETRY_DIV      (3)
#define ASSISTANT_ANALYSIS_DIV       (1)
#define ASSISTANT_TELEMETRY_CHANNELS (8)
#endif
#define WIFI_MODULE_RETRY_COUNT       (2)
#define WIFI_HOTSPOT_RETRY_COUNT      (2)
#define WIFI_TCP_RETRY_COUNT          (1)

typedef enum
{
    TARGET_CONTROL_TRACK = 0,
    TARGET_CONTROL_APPROACH,
    TARGET_CONTROL_REVERSE_PAUSE,
    TARGET_CONTROL_REVERSE_SEARCH,
    TARGET_CONTROL_REVERSE_OBSERVE,
    TARGET_CONTROL_HOLD,
    TARGET_CONTROL_COOLDOWN,
}target_control_state_enum;

uint8 far image_copy[MT9V03X_H][MT9V03X_W];
static volatile uint32 target_control_ms = 0;
// 编码器固定周期(20ms)采样计数, 在1ms PIT中断里递减
static volatile uint16 encoder_ms_count = 0;
static volatile uint8 roundabout_imu_ms_count = 0;

static void target_control_tick(void)
{
    target_control_ms++;

    roundabout_imu_ms_count++;
    if(roundabout_imu_ms_count >= 5)
    {
        roundabout_imu_ms_count = 0;
        image_roundabout_imu_tick_5ms();
    }

    // 每 20ms 在中断里直接采样编码器 (采样周期严格=20ms, 不受主循环影响)
    encoder_ms_count++;
    if(encoder_ms_count >= 20)
    {
        encoder_ms_count = 0;
        car_encoder_sample();
    }
}

#if CAR_ASSISTANT_ENABLE
static uint8 assistant_network_init(void)
{
    uint8 attempt;

    for(attempt = 1; attempt <= WIFI_MODULE_RETRY_COUNT; attempt++)
    {
        printf("WiFi module init attempt %d/%d.\r\n",
            (int)attempt, WIFI_MODULE_RETRY_COUNT);
        if(0 == wifi_spi_init(NULL, NULL))//��ʼ��WIFIģ��
        {
            break;
        }

        printf("WiFi module no response or SPI init failed, check SPI/RST/INT.\r\n");
        system_delay_ms(100);
    }

    if(attempt > WIFI_MODULE_RETRY_COUNT)//�������Դ�����δ�ɹ�
    {
        printf("WiFi module unavailable, continue without assistant.\r\n");
        return 0;
    }

    printf("WiFi module ready, version: %s, MAC: %s.\r\n",
        wifi_spi_version, wifi_spi_mac_addr);

    for(attempt = 1; attempt <= WIFI_HOTSPOT_RETRY_COUNT; attempt++)//�����ȵ�
    {
        printf("WiFi hotspot connect attempt %d/%d.\r\n",
            (int)attempt, WIFI_HOTSPOT_RETRY_COUNT);
        if(0 == wifi_spi_wifi_connect(WIFI_SSID_TEST, WIFI_PASSWORD_TEST))
        {
            break;
        }

        printf("WiFi hotspot connect failed.\r\n");
        system_delay_ms(100);
    }

    if(attempt > WIFI_HOTSPOT_RETRY_COUNT)
    {
        printf("WiFi hotspot unavailable, continue without assistant.\r\n");
        return 0;
    }

    printf("WiFi hotspot connected, module IP: %s.\r\n", wifi_spi_ip_addr_port);

    for(attempt = 1; attempt <= WIFI_TCP_RETRY_COUNT; attempt++)
    {
        printf("TCP server connect attempt %d/%d.\r\n",
            (int)attempt, WIFI_TCP_RETRY_COUNT);
        if(0 == wifi_spi_socket_connect(
            "TCP",
            WIFI_SPI_TARGET_IP,
            WIFI_SPI_TARGET_PORT,
            WIFI_SPI_LOCAL_PORT))
        {
            break;
        }

        printf("WiFi connected, but TCP server connect failed.\r\n");
        system_delay_ms(100);
    }

    if(attempt > WIFI_TCP_RETRY_COUNT)
    {
        printf("TCP server unavailable, continue without assistant.\r\n");
        return 0;
    }

    printf("Seekfree assistant network connected.\r\n");
    return 1;
}

static volatile uint32 telemetry_call_count = 0;  // 诊断: 遥测发送次数(全局volatile)
// 助手发送模式(由上位机参数通道2控制):
//   1: 边线 + 遥测 (默认, 不发图像节省带宽)
//   2: 图像 + 边线 + 遥测 (全功能调试)
//   3: 只发边线 (最小数据量)
//   4: 全停 (不发送任何助手数据)
#if AI_DATA_COLLECTION_ENABLE
static volatile uint8 assistant_send_mode = 2;
#else
static volatile uint8 assistant_send_mode = 1;
#endif

#if AI_DATA_COLLECTION_ENABLE && AI_TIMING_DIAG_ENABLE
static volatile uint32 diag_frame_interval_ms = 0;
static volatile uint32 diag_process_time_ms = 0;
static volatile uint32 diag_send_image_time_ms = 0;
static volatile uint32 diag_send_telemetry_time_ms = 0;
#endif

static void assistant_send_telemetry(uint8 target_state)
{
    int16 far_error;
    int16 near_error;
    uint8 status_flags;
#if AI_DATA_COLLECTION_ENABLE && AI_TIMING_DIAG_ENABLE
    uint32 telemetry_start_ms;
#endif

    telemetry_call_count++;
#if AI_DATA_COLLECTION_ENABLE && AI_TIMING_DIAG_ENABLE
    telemetry_start_ms = target_control_ms;
#endif

    seekfree_assistant_oscilloscope_data.channel_num = ASSISTANT_TELEMETRY_CHANNELS;
#if AI_DATA_COLLECTION_ENABLE
    far_error = image_get_error_average(CAR_ERROR_FAR_ROW_TOP, CAR_ERROR_FAR_ROW_BOTTOM);
    near_error = image_get_error_average(CAR_ERROR_NEAR_ROW_TOP, CAR_ERROR_NEAR_ROW_BOTTOM);
    // Dataset v2 status: bits 0..1 track state, bit 2 run, bit 3 differential,
    // bits 4..6 target control state. This leaves room to duplicate frame_id in packet B.
    status_flags = (uint8)(image_get_track_state() & 0x03);
    if(car_run_enable)
    {
        status_flags |= 0x04;
    }
    if(car_get_differential_active())
    {
        status_flags |= 0x08;
    }
    status_flags |= (uint8)((target_state & 0x07) << 4);
#if AI_TIMING_DIAG_ENABLE
    status_flags |= 0x80;
#endif

    // Packet A (8 channels): image and visual state.
    seekfree_assistant_oscilloscope_data.dat[0]  = (float)telemetry_call_count;
    seekfree_assistant_oscilloscope_data.dat[1]  = (float)target_control_ms;
    seekfree_assistant_oscilloscope_data.dat[2]  = (float)image_threshold;
    seekfree_assistant_oscilloscope_data.dat[3]  = (float)status_flags;
    seekfree_assistant_oscilloscope_data.dat[4]  = (float)image_get_confidence();
    seekfree_assistant_oscilloscope_data.dat[5]  = (float)far_error;
    seekfree_assistant_oscilloscope_data.dat[6]  = (float)near_error;
    seekfree_assistant_oscilloscope_data.dat[7]  = (float)car_visual_error;
    seekfree_assistant_oscilloscope_send(&seekfree_assistant_oscilloscope_data);

    // Packet B (7 channels): duplicate frame id plus actuator/encoder state.
    seekfree_assistant_oscilloscope_data.channel_num = 7;
    seekfree_assistant_oscilloscope_data.dat[0] = (float)telemetry_call_count;
#if AI_TIMING_DIAG_ENABLE
    seekfree_assistant_oscilloscope_data.dat[1] = (float)diag_frame_interval_ms;
    seekfree_assistant_oscilloscope_data.dat[2] = (float)diag_process_time_ms;
    seekfree_assistant_oscilloscope_data.dat[3] = (float)diag_send_image_time_ms;
    seekfree_assistant_oscilloscope_data.dat[4] = (float)diag_send_telemetry_time_ms;
    seekfree_assistant_oscilloscope_data.dat[5] = (float)car_get_steer_offset();
    seekfree_assistant_oscilloscope_data.dat[6] = (float)car_steer_angle;
#else
    seekfree_assistant_oscilloscope_data.dat[1] = (float)car_get_steer_offset();
    seekfree_assistant_oscilloscope_data.dat[2] = (float)car_steer_angle;
    seekfree_assistant_oscilloscope_data.dat[3] = (float)car_get_encoder_left();
    seekfree_assistant_oscilloscope_data.dat[4] = (float)car_get_encoder_right();
    seekfree_assistant_oscilloscope_data.dat[5] = (float)car_get_left_duty();
    seekfree_assistant_oscilloscope_data.dat[6] = (float)car_get_right_duty();
#endif
    seekfree_assistant_oscilloscope_send(&seekfree_assistant_oscilloscope_data);
#if AI_TIMING_DIAG_ENABLE
    diag_send_telemetry_time_ms = (uint32)(target_control_ms - telemetry_start_ms);
#endif
#else
    // 通道分配(电机/舵机/编码器数据):
    // 0: 目标状态  1: 视觉误差  2: 舵机角度指令
    // 3: 左轮编码器(实际转速)  4: 右轮编码器(实际转速)
    // 5: 左电机duty指令  6: 右电机duty指令  7: 诊断-遥测调用计数
    seekfree_assistant_oscilloscope_data.dat[0] = (float)roundabout_state;
    seekfree_assistant_oscilloscope_data.dat[1] = (float)car_visual_error;
    seekfree_assistant_oscilloscope_data.dat[2] = (float)car_steer_angle;
    seekfree_assistant_oscilloscope_data.dat[3] = (float)roundabout_confidence;
    seekfree_assistant_oscilloscope_data.dat[4] = (float)roundabout_hole_rows;
    seekfree_assistant_oscilloscope_data.dat[5] = (float)roundabout_hole_width;
    seekfree_assistant_oscilloscope_data.dat[6] = (float)roundabout_corner_x;
    // IMU angle is stored in 0.1 degree units; send real degrees to the host.
    seekfree_assistant_oscilloscope_data.dat[7] = (float)roundabout_turn_angle_x10 / 10.0f;
    seekfree_assistant_oscilloscope_send(&seekfree_assistant_oscilloscope_data);
#endif
}
#endif

void main(void)
{
    uint8 send_div = 0;
    uint8 debug_div = 0;
    uint8 telemetry_div = 0;
    uint8 assistant_analysis_div = 0;
    uint8 assistant_ready = 0;
    uint8 laser_test_fired = 0;
    uint16 laser_test_delay = 0;
    target_control_state_enum target_control_state = TARGET_CONTROL_TRACK;
    uint8 target_stop_stable_frames = 0;
    uint8 target_cooldown_clear_frames = 0;
    int16 target_last_y_error = 0;
    uint32 target_hold_start_ms = 0;
    uint32 target_reverse_start_ms = 0;
    uint32 target_observe_start_ms = 0;
#if AI_DATA_COLLECTION_ENABLE && AI_TIMING_DIAG_ENABLE
    uint32 diag_last_frame_start_ms = 0;
    uint32 diag_frame_start_ms = 0;
    uint32 diag_send_start_ms = 0;
#endif

    clock_init(SYSTEM_CLOCK_124M);
    debug_init();
    // laser_mark_init();   // Disabled while tuning line-following speed.
    
    // 直接操作寄存器设置 P7.0 为推挽输出高电平 (绕过库函数)
    P7M1 &= ~(1 << 0);   // P7.0 推挽: M1=0
    P7M0 |= (1 << 0);    // P7.0 推挽: M0=1
    P7 &= ~(1 << 0);     // P7.0 空闲保持低电平，用于测量图像发送耗时

#if CAR_ASSISTANT_ENABLE
    assistant_ready = assistant_network_init();
#endif

    while(mt9v03x_init())
    {
        system_delay_ms(100);
        printf("mt9v03x init error, try again.\r\n");
    }
    car_control_init();
    if(image_roundabout_imu_init())
    {
        printf("imu660rb init failed, roundabout IMU exit disabled.\r\n");
    }
    else
    {
        printf("imu660rb ready, gyro z bias: %d.\r\n", (int)roundabout_gyro_z_bias);
    }
    pit_ms_init(TIM17_PIT, 1, target_control_tick);

#if CAR_ASSISTANT_ENABLE
    if(assistant_ready)
    {
        seekfree_assistant_interface_init(SEEKFREE_ASSISTANT_WIFI_SPI);
        seekfree_assistant_init();
#if AI_DATA_COLLECTION_ENABLE
        // Show the binary image used by the line detector. This makes boundary
        // debugging more reliable when raw grayscale transmission tears.
        seekfree_assistant_camera_information_config(SEEKFREE_ASSISTANT_MT9V03X, bin_image[0], MT9V03X_W, MT9V03X_H);
#else
        seekfree_assistant_camera_information_config(SEEKFREE_ASSISTANT_MT9V03X, bin_image[0], MT9V03X_W, MT9V03X_H);
#endif
        seekfree_assistant_camera_boundary_config(X_BOUNDARY, MT9V03X_H, debug_l_border_raw, debug_center_line_raw, debug_r_border_raw, NULL, NULL, NULL);
        printf("Seekfree assistant ready.\r\n");
    }
#endif

   
    while(1)
    {
        if(mt9v03x_finish_flag)
        {
#if AI_DATA_COLLECTION_ENABLE && AI_TIMING_DIAG_ENABLE
            diag_frame_start_ms = target_control_ms;
            if(0 == diag_last_frame_start_ms)
            {
                diag_frame_interval_ms = 0;
            }
            else
            {
                diag_frame_interval_ms = (uint32)(diag_frame_start_ms - diag_last_frame_start_ms);
            }
            diag_last_frame_start_ms = diag_frame_start_ms;
#endif
            memcpy(image_copy[0], mt9v03x_image[0], MT9V03X_IMAGE_SIZE);
            mt9v03x_finish_flag = 0;

            image_process_from(image_copy[0]);
#if PHOTO_TARGET_CONTROL_ENABLE
            photo_target_update(image_copy[0]);
#else
            photo_target_reset_detection();
#endif

            // Reverse states use a separately calibrated steering center.
            if((TARGET_CONTROL_REVERSE_PAUSE != target_control_state)
            && (TARGET_CONTROL_REVERSE_SEARCH != target_control_state)
            && (TARGET_CONTROL_REVERSE_OBSERVE != target_control_state))
            {
                car_control_update();
            }
            if(TARGET_CONTROL_TRACK == target_control_state)
            {
                if(photo_target_valid)
                {
                    target_control_state = TARGET_CONTROL_APPROACH;
                    target_stop_stable_frames = 0;
                    target_last_y_error = (int16)PHOTO_TARGET_AIM_Y - (int16)photo_target_y;
                    car_target_speed_update(target_last_y_error);
                }
            }
            else if(TARGET_CONTROL_APPROACH == target_control_state)
            {
                if(photo_target_valid)
                {
                    target_last_y_error = (int16)PHOTO_TARGET_AIM_Y - (int16)photo_target_y;
                    car_target_speed_update(target_last_y_error);

                    if(photo_target_valid
                    && (target_last_y_error >= -CAR_TARGET_Y_DEADBAND)
                    && (target_last_y_error <= CAR_TARGET_Y_DEADBAND))
                    {
                        if(target_stop_stable_frames < TARGET_STOP_STABLE_FRAMES)
                        {
                            target_stop_stable_frames++;
                        }
                    }
                    else
                    {
                        target_stop_stable_frames = 0;
                    }

                    if(target_stop_stable_frames >= TARGET_STOP_STABLE_FRAMES)
                    {
                        car_target_speed_stop();
                        target_control_state = TARGET_CONTROL_HOLD;
                        target_hold_start_ms = target_control_ms;
                        photo_target_consume_fire_request();
#if PHOTO_TARGET_LASER_ENABLE
                        laser_mark_request_fire(LASER_MARK_FIRE_FRAMES);
#else
                        laser_mark_request_beep(LASER_MARK_FIRE_FRAMES);
#endif
                    }
                }
                else
                {
                    target_stop_stable_frames = 0;
                    target_reverse_start_ms = target_control_ms;
                    target_control_state = TARGET_CONTROL_REVERSE_PAUSE;
                    car_target_reverse_begin();
                    photo_target_consume_fire_request();
                }
            }
            else if(TARGET_CONTROL_REVERSE_PAUSE == target_control_state)
            {
                car_target_reverse_stop();
            }
            else if(TARGET_CONTROL_REVERSE_SEARCH == target_control_state)
            {
                car_target_reverse_update();
            }
            else if(TARGET_CONTROL_REVERSE_OBSERVE == target_control_state)
            {
                car_target_reverse_stop();
                if(photo_target_valid)
                {
                    target_control_state = TARGET_CONTROL_HOLD;
                    target_hold_start_ms = target_control_ms;
                    photo_target_consume_fire_request();
#if PHOTO_TARGET_LASER_ENABLE
                    laser_mark_request_fire(LASER_MARK_FIRE_FRAMES);
#else
                    laser_mark_request_beep(LASER_MARK_FIRE_FRAMES);
#endif
                }
            }
            else if(TARGET_CONTROL_HOLD == target_control_state)
            {
                car_target_speed_stop();
                if((uint32)(target_control_ms - target_hold_start_ms) >= TARGET_HOLD_TIME_MS)
                {
                    target_control_state = TARGET_CONTROL_COOLDOWN;
                    target_cooldown_clear_frames = 0;
                    car_target_speed_reset();
                }
            }
            else
            {
                photo_target_consume_fire_request();
                if(photo_target_valid)
                {
                    target_cooldown_clear_frames = 0;
                }
                else
                {
                    if(target_cooldown_clear_frames < TARGET_COOLDOWN_CLEAR_FRAMES)
                    {
                        target_cooldown_clear_frames++;
                    }
                    if(target_cooldown_clear_frames >= TARGET_COOLDOWN_CLEAR_FRAMES)
                    {
                        target_control_state = TARGET_CONTROL_TRACK;
                        target_cooldown_clear_frames = 0;
                        car_target_speed_reset();
                    }
                }
            }

#if AI_DATA_COLLECTION_ENABLE && AI_TIMING_DIAG_ENABLE
            diag_process_time_ms = (uint32)(target_control_ms - diag_frame_start_ms);
#endif

#if LASER_MARK_TEST_ENABLE
            if((0 == laser_test_fired) && (image_get_confidence() >= CAR_MOTOR_CONF_MIN))
            {
                laser_test_delay++;
                if(laser_test_delay >= 30)
                {
                    laser_test_fired = 1;
                    laser_mark_request_fire(LASER_MARK_FIRE_FRAMES);
                }
            }
#endif
            // laser_mark_update();   // Disabled while tuning line-following speed.

#if CAR_ASSISTANT_ENABLE
            if(assistant_ready)
            {
                assistant_analysis_div++;
                if(assistant_analysis_div >= ASSISTANT_ANALYSIS_DIV)
                {
                    assistant_analysis_div = 0;
                    seekfree_assistant_data_analysis();
                }
                if(seekfree_assistant_parameter_update_flag[0])
                {
                    seekfree_assistant_parameter_update_flag[0] = 0;
                    car_control_set_enable((uint8)(seekfree_assistant_parameter[0] > 0.5f));
                    printf("CH1 recv: %.2f -> enable=%d\r\n",
                           (double)seekfree_assistant_parameter[0],
                           (int)car_run_enable);
                }
                // 通道2: 助手发送模式 (1=图像+边线+遥测 2=边线+遥测 3=只边线 4=全停)
                if(seekfree_assistant_parameter_update_flag[1])
                {
                    seekfree_assistant_parameter_update_flag[1] = 0;
                    assistant_send_mode = (uint8)(seekfree_assistant_parameter[1] + 0.5f);
                    if(assistant_send_mode < 1) assistant_send_mode = 1;
                    if(assistant_send_mode > 4) assistant_send_mode = 4;
                    printf("assistant mode %d.\r\n", assistant_send_mode);
                }

                // 通道3: 舵机P增益 KP
                if(seekfree_assistant_parameter_update_flag[2])
                {
                    seekfree_assistant_parameter_update_flag[2] = 0;
                    car_steer_kp = seekfree_assistant_parameter[2];
                    printf("steer KP = %.3f\r\n", (double)car_steer_kp);
                }
                // 通道4: 舵机D增益 KD
                if(seekfree_assistant_parameter_update_flag[3])
                {
                    seekfree_assistant_parameter_update_flag[3] = 0;
                    car_steer_kd = seekfree_assistant_parameter[3];
                    printf("steer KD = %.3f\r\n", (double)car_steer_kd);
                }
                // 通道5: 舵机限幅 Limit (整数)
                if(seekfree_assistant_parameter_update_flag[4])
                {
                    seekfree_assistant_parameter_update_flag[4] = 0;
                    car_steer_limit = (int16)(seekfree_assistant_parameter[4] + 0.5f);
                    if(car_steer_limit < 1)   car_steer_limit = 1;
                    if(car_steer_limit > 30)  car_steer_limit = 30;
                    printf("steer LIMIT = %d\r\n", (int)car_steer_limit);
                }
                // 通道6: 左轮速度P增益
                if(seekfree_assistant_parameter_update_flag[5])
                {
                    seekfree_assistant_parameter_update_flag[5] = 0;
                    car_speed_kp_left = seekfree_assistant_parameter[5];
                    car_speed_pid_reset();   // 改增益后清积分避免冲击
                    printf("speed KP_L = %.3f\r\n", (double)car_speed_kp_left);
                }
                // 通道7: 左轮速度I增益
                if(seekfree_assistant_parameter_update_flag[6])
                {
                    seekfree_assistant_parameter_update_flag[6] = 0;
                    car_speed_ki_left = seekfree_assistant_parameter[6];
                    printf("speed KI_L = %.3f\r\n", (double)car_speed_ki_left);
                }
                // 通道8: 左轮速度D增益
                if(seekfree_assistant_parameter_update_flag[7])
                {
                    seekfree_assistant_parameter_update_flag[7] = 0;
                    car_speed_kd_left = seekfree_assistant_parameter[7];
                    printf("speed KD_L = %.3f\r\n", (double)car_speed_kd_left);
                }
                // 通道9: 右轮速度P增益
                if(seekfree_assistant_parameter_update_flag[8])
                {
                    seekfree_assistant_parameter_update_flag[8] = 0;
                    car_speed_kp_right = seekfree_assistant_parameter[8];
                    car_speed_pid_reset();
                    printf("speed KP_R = %.3f\r\n", (double)car_speed_kp_right);
                }
                // 通道10: 右轮速度I增益
                if(seekfree_assistant_parameter_update_flag[9])
                {
                    seekfree_assistant_parameter_update_flag[9] = 0;
                    car_speed_ki_right = seekfree_assistant_parameter[9];
                    printf("speed KI_R = %.3f\r\n", (double)car_speed_ki_right);
                }
                // 通道11: 右轮速度D增益
                if(seekfree_assistant_parameter_update_flag[10])
                {
                    seekfree_assistant_parameter_update_flag[10] = 0;
                    car_speed_kd_right = seekfree_assistant_parameter[10];
                    printf("speed KD_R = %.3f\r\n", (double)car_speed_kd_right);
                }

                debug_div++;
                if(debug_div >= 5)
                {
                    debug_div = 0;
                    printf("target state:%d cand:%d valid:%d stable:%d x:%d y:%d yerr:%d w:%d h:%d conf:%d\r\n",
                           (int)target_control_state,
                           (int)photo_target_candidate, (int)photo_target_valid,
                           (int)photo_target_stable,
                           (int)photo_target_x, (int)photo_target_y,
                           (int)target_last_y_error,
                           (int)photo_target_w, (int)photo_target_h,
                           (int)image_get_confidence());
                }

                send_div++;
                if(send_div >= ASSISTANT_SEND_DIV)
                {
                    send_div = 0;
                    // 模式1/3: 只发边线  模式2: 发图像+边线  模式4: 不发
                    if(2 == assistant_send_mode)
                    {
                        P7 |= (1 << 0);
#if AI_DATA_COLLECTION_ENABLE && AI_TIMING_DIAG_ENABLE
                        diag_send_start_ms = target_control_ms;
#endif
                        seekfree_assistant_camera_send();   // 内部发图像+边线
#if AI_DATA_COLLECTION_ENABLE && AI_TIMING_DIAG_ENABLE
                        diag_send_image_time_ms = (uint32)(target_control_ms - diag_send_start_ms);
#endif
                        P7 &= ~(1 << 0);
                    }
                    else if((1 == assistant_send_mode) || (3 == assistant_send_mode))
                    {
                        // 只发边线, 不发图像(节省带宽)
#if AI_DATA_COLLECTION_ENABLE && AI_TIMING_DIAG_ENABLE
                        diag_send_start_ms = target_control_ms;
#endif
                        seekfree_assistant_camera_dot_only_send();
#if AI_DATA_COLLECTION_ENABLE && AI_TIMING_DIAG_ENABLE
                        diag_send_image_time_ms = (uint32)(target_control_ms - diag_send_start_ms);
#endif
                    }
                    // 模式4: 什么都不发
                }

                telemetry_div++;
                if(telemetry_div >= ASSISTANT_TELEMETRY_DIV)
                {
                    telemetry_div = 0;
                    // 模式1/2: 发遥测  模式3/4: 不发遥测
                    if((1 == assistant_send_mode) || (2 == assistant_send_mode))
                    {
                        assistant_send_telemetry((uint8)target_control_state);
                    }
                }
            }
#endif
        }

        if((TARGET_CONTROL_REVERSE_PAUSE == target_control_state)
        && ((uint32)(target_control_ms - target_reverse_start_ms) >= TARGET_REVERSE_PAUSE_MS))
        {
            photo_target_reset_detection();
            target_reverse_start_ms = target_control_ms;
            target_control_state = TARGET_CONTROL_REVERSE_SEARCH;
            car_target_reverse_update();
        }

        if((TARGET_CONTROL_REVERSE_SEARCH == target_control_state)
        && ((uint32)(target_control_ms - target_reverse_start_ms) >= TARGET_REVERSE_SEARCH_MS))
        {
            car_target_reverse_stop();
            photo_target_consume_fire_request();
            photo_target_reset_detection();
            target_observe_start_ms = target_control_ms;
            target_control_state = TARGET_CONTROL_REVERSE_OBSERVE;
        }

        if((TARGET_CONTROL_REVERSE_OBSERVE == target_control_state)
        && ((uint32)(target_control_ms - target_observe_start_ms) >= TARGET_REVERSE_OBSERVE_MS))
        {
            car_target_reverse_stop();
            photo_target_reset_detection();
            target_control_state = TARGET_CONTROL_COOLDOWN;
            target_cooldown_clear_frames = 0;
            car_target_speed_reset();
        }

        
    }
}











































