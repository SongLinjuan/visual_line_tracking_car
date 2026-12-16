#ifndef _IMAGE_H_
#define _IMAGE_H_

#include "zf_common_headfile.h"

#define IMAGE_H                 (MT9V03X_H)
#define IMAGE_W                 (MT9V03X_W)

#define IMAGE_WHITE             (255)
#define IMAGE_BLACK             (0)
#define IMAGE_BORDER_MIN        (1)
#define IMAGE_BORDER_MAX        (IMAGE_W - 2)
#define IMAGE_SEARCH_POINTS     (IMAGE_H * 3)

#define IMAGE_VALID_ROW_TOP     (10)
#define IMAGE_VALID_ROW_BOTTOM  (118)
#define IMAGE_ROAD_WIDTH_MIN    (25)
#define IMAGE_ROAD_WIDTH_MAX    (175)
#define IMAGE_BORDER_JUMP_MAX   (8)
#define IMAGE_ENABLE_BORDER_REPAIR  (1)
#define IMAGE_WHITE_COLUMN_STEP     (3)      // Longest-white-column search scans one column and skips two.
#define IMAGE_WHITE_COLUMN_MIN      (5)

typedef enum
{
    TRACK_STATE_LOST = 0,
    TRACK_STATE_NORMAL,
    TRACK_STATE_CROSS,
    TRACK_STATE_WIDE,
} track_state_enum;

typedef enum
{
    ROUNDABOUT_NONE = 0,
    ROUNDABOUT_LEFT_CANDIDATE = 1,
    ROUNDABOUT_LEFT_PRE_ENTER = 2,
    ROUNDABOUT_LEFT_ENTER = 3,
    ROUNDABOUT_LEFT_EXIT = 4,
    ROUNDABOUT_LEFT_FINISH = 5,
} roundabout_state_enum;

extern volatile uint8 roundabout_state;
extern uint8 roundabout_confidence;
extern uint8 roundabout_hole_rows;
extern uint8 roundabout_hole_width;
extern uint8 roundabout_hole_x;
extern uint8 roundabout_hole_y;
extern uint8 roundabout_corner_x;
extern uint8 roundabout_corner_y;
extern uint8 image_threshold;
extern uint8 far bin_image[IMAGE_H][IMAGE_W];
extern uint8 l_border[IMAGE_H];
extern uint8 r_border[IMAGE_H];
extern uint8 center_line[IMAGE_H];
extern uint8 debug_l_border_raw[IMAGE_H];
extern uint8 debug_r_border_raw[IMAGE_H];
extern uint8 debug_center_line_raw[IMAGE_H];
extern uint8 image_valid;
extern uint8 track_confidence;
extern uint8 track_valid_rows;
extern uint8 track_state;
extern volatile int32 roundabout_turn_raw_sum;
extern volatile uint16 roundabout_turn_angle_x10;
extern int16 roundabout_gyro_z_bias;
extern uint8 roundabout_imu_ready;

void  image_process(void);
void  image_process_from(uint8 *image);
int16 image_get_error(uint8 row);
int16 image_get_error_average(uint8 start_row, uint8 end_row);
uint8 image_get_confidence(void);
uint8 image_get_track_state(void);
uint8 image_roundabout_imu_init(void);
void image_roundabout_imu_tick_5ms(void);

#endif
