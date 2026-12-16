#ifndef _LASER_MARK_H_
#define _LASER_MARK_H_

#include "zf_common_headfile.h"

// Seekfree STC32G144K246 motherboard pins.
#define LASER_MARK_LASER_PIN       (IO_P67)
#define LASER_MARK_BUZZER_PIN      (IO_P65)

// Real car check: this laser head is active-high, low level keeps it off.
#define LASER_MARK_LASER_ON        (GPIO_HIGH)
#define LASER_MARK_LASER_OFF       (GPIO_LOW)

// The buzzer level can be changed here if the real module is active-low.
#define LASER_MARK_BUZZER_ON       (GPIO_HIGH)
#define LASER_MARK_BUZZER_OFF      (GPIO_LOW)

// One image frame update is roughly 5-6 FPS in the current debug image stream.
#define LASER_MARK_FIRE_FRAMES     (2)
#define LASER_MARK_LOCK_FRAMES     (30)

extern uint8 laser_mark_busy;

void laser_mark_init(void);
void laser_mark_request_fire(uint16 frames);
void laser_mark_request_beep(uint16 frames);
void laser_mark_update(void);
void laser_mark_force_off(void);

#endif

