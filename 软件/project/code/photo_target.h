#ifndef _PHOTO_TARGET_H_
#define _PHOTO_TARGET_H_

#include "zf_common_headfile.h"
#include "image.h"

// Simple target detector:
// 1. Search black-white and white-black transitions between the road borders.
// 2. Reject a horizontal white segment that is too narrow.
// 3. Verify that its midpoint is white.
// 4. Search upward and downward for white-black transitions.
// 5. Use the horizontal and vertical midpoints as the target center.
#define PHOTO_TARGET_ROI_TOP              (25)
#define PHOTO_TARGET_ROI_BOTTOM           (115)
#define PHOTO_TARGET_ROAD_MARGIN          (6)

#define PHOTO_TARGET_THRESHOLD_OFFSET     (5)
#define PHOTO_TARGET_INNER_W_MIN          (5)
#define PHOTO_TARGET_INNER_W_MAX          (72)
#define PHOTO_TARGET_INNER_H_MIN          (5)
#define PHOTO_TARGET_INNER_H_MAX          (68)
#define PHOTO_TARGET_ASPECT_DIFF_MAX      (18)

// Fire only after stable recognition for several frames.
#define PHOTO_TARGET_STABLE_FRAMES        (2)
#define PHOTO_TARGET_CENTER_JUMP_MAX      (20)
#define PHOTO_TARGET_RESET_FRAMES         (8)

// Laser/camera alignment. These two values must be calibrated on the real car.
#define PHOTO_TARGET_AIM_X                (IMAGE_W / 2)
#define PHOTO_TARGET_AIM_Y                (82)
#define PHOTO_TARGET_AIM_X_TOL            (18)
#define PHOTO_TARGET_AIM_Y_TOL            (33)

extern uint8 photo_target_valid;
extern uint8 photo_target_candidate;
extern uint8 photo_target_aligned;
extern uint8 photo_target_stable;
extern uint8 photo_target_x;
extern uint8 photo_target_y;
extern uint8 photo_target_w;
extern uint8 photo_target_h;

void photo_target_update(uint8 *gray_image);
void photo_target_reset_detection(void);
uint8 photo_target_consume_fire_request(void);

#endif






