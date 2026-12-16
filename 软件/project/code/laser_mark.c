#include "laser_mark.h"

uint8 laser_mark_busy = 0;

static uint16 fire_count = 0;
static uint16 beep_count = 0;
static uint16 lock_count = 0;

static void laser_mark_set(uint8 enable)
{
    gpio_set_level(LASER_MARK_LASER_PIN, enable ? LASER_MARK_LASER_ON : LASER_MARK_LASER_OFF);
    gpio_set_level(LASER_MARK_BUZZER_PIN, enable ? LASER_MARK_BUZZER_ON : LASER_MARK_BUZZER_OFF);
}

static void laser_mark_set_split(uint8 laser_enable, uint8 buzzer_enable)
{
    gpio_set_level(LASER_MARK_LASER_PIN, laser_enable ? LASER_MARK_LASER_ON : LASER_MARK_LASER_OFF);
    gpio_set_level(LASER_MARK_BUZZER_PIN, buzzer_enable ? LASER_MARK_BUZZER_ON : LASER_MARK_BUZZER_OFF);
}

void laser_mark_init(void)
{
    gpio_init(LASER_MARK_LASER_PIN, GPO, LASER_MARK_LASER_OFF, GPO_PUSH_PULL);
    gpio_init(LASER_MARK_BUZZER_PIN, GPO, LASER_MARK_BUZZER_OFF, GPO_PUSH_PULL);
    laser_mark_force_off();
}

void laser_mark_force_off(void)
{
    fire_count = 0;
    beep_count = 0;
    lock_count = 0;
    laser_mark_busy = 0;
    laser_mark_set(0);
}

void laser_mark_request_fire(uint16 frames)
{
    if((0 == frames) || (0 != fire_count) || (0 != lock_count))
    {
        return;
    }

    fire_count = frames;
    laser_mark_busy = 1;
    laser_mark_set(1);
}

void laser_mark_request_beep(uint16 frames)
{
    if((0 == frames) || (0 != beep_count) || (0 != lock_count))
    {
        return;
    }

    beep_count = frames;
    lock_count = LASER_MARK_LOCK_FRAMES;
    laser_mark_set_split(0, 1);
}

void laser_mark_update(void)
{
    if(fire_count > 0)
    {
        fire_count--;
        if(0 == fire_count)
        {
            laser_mark_busy = 0;
            lock_count = LASER_MARK_LOCK_FRAMES;
            laser_mark_set(0);
        }
        return;
    }

    if(beep_count > 0)
    {
        beep_count--;
        if(0 == beep_count)
        {
            laser_mark_set_split(0, 0);
        }
        else
        {
            laser_mark_set_split(0, 1);
        }
        return;
    }

    if(lock_count > 0)
    {
        lock_count--;
    }

    laser_mark_set_split(0, 0);
}
