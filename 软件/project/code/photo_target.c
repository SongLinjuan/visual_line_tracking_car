#include "photo_target.h"

uint8 photo_target_valid = 0;
uint8 photo_target_candidate = 0;
uint8 photo_target_aligned = 0;
uint8 photo_target_stable = 0;
uint8 photo_target_x = 0;
uint8 photo_target_y = 0;
uint8 photo_target_w = 0;
uint8 photo_target_h = 0;

static uint8 last_x = 0;
static uint8 last_y = 0;
static uint8 lost_count = 0;
static uint8 fired_latch = 0;
static uint8 fire_request = 0;
static uint8 *target_gray_image = NULL;
static uint8 target_threshold = 0;

static uint8 abs_diff_u8(uint8 a, uint8 b)
{
    return (a > b) ? (a - b) : (b - a);
}

static uint8 in_range_u8(uint8 value, uint8 min, uint8 max)
{
    return (uint8)((value >= min) && (value <= max));
}

static uint8 target_pixel(uint8 x, uint8 y)
{
    return (target_gray_image[(uint16)y * IMAGE_W + x] > target_threshold)
        ? IMAGE_WHITE : IMAGE_BLACK;
}

static uint8 target_center_aligned(uint8 x, uint8 y)
{
    return (uint8)((abs_diff_u8(x, PHOTO_TARGET_AIM_X) <= PHOTO_TARGET_AIM_X_TOL)
               && (abs_diff_u8(y, PHOTO_TARGET_AIM_Y) <= PHOTO_TARGET_AIM_Y_TOL));
}

static uint8 find_horizontal_inner_edges(uint8 row, uint8 *left, uint8 *right)
{
    uint8 x;
    uint8 start_x;
    uint8 end_x;
    uint8 left_edge;
    uint8 right_edge;

    if((row < PHOTO_TARGET_ROI_TOP) || (row > PHOTO_TARGET_ROI_BOTTOM))
    {
        return 0;
    }

    if((r_border[row] <= l_border[row]) || ((r_border[row] - l_border[row]) < PHOTO_TARGET_INNER_W_MIN))
    {
        return 0;
    }

    start_x = l_border[row] + PHOTO_TARGET_ROAD_MARGIN;
    end_x = r_border[row] - PHOTO_TARGET_ROAD_MARGIN;

    if((start_x < 2) || (end_x > IMAGE_W - 3) || (start_x >= end_x))
    {
        return 0;
    }

    left_edge = 0;
    right_edge = 0;

    for(x = start_x + 1; x < end_x; x++)
    {
        if((target_pixel(x - 1, row) == IMAGE_BLACK) && (target_pixel(x, row) == IMAGE_WHITE))
        {
            left_edge = x;
            break;
        }
    }

    if(0 == left_edge)
    {
        return 0;
    }

    x = left_edge + PHOTO_TARGET_INNER_W_MIN;
    while(x < end_x)
    {
        if((target_pixel(x - 1, row) == IMAGE_WHITE) && (target_pixel(x, row) == IMAGE_BLACK))
        {
            right_edge = x - 1;
            break;
        }
        x++;
    }

    if((0 == right_edge) || (right_edge <= left_edge))
    {
        return 0;
    }

    *left = left_edge;
    *right = right_edge;
    return 1;
}

static uint8 find_vertical_inner_edges(uint8 cx, uint8 cy, uint8 *top, uint8 *bottom)
{
    uint8 y;
    uint8 top_edge;
    uint8 bottom_edge;

    if((cx < 2) || (cx > IMAGE_W - 3) || (cy <= PHOTO_TARGET_ROI_TOP) || (cy >= PHOTO_TARGET_ROI_BOTTOM))
    {
        return 0;
    }

    top_edge = 0;
    bottom_edge = 0;

    y = cy;
    while(y > PHOTO_TARGET_ROI_TOP)
    {
        if((target_pixel(cx, y) == IMAGE_WHITE) && (target_pixel(cx, y - 1) == IMAGE_BLACK))
        {
            top_edge = y;
            break;
        }
        y--;
    }

    for(y = cy; y < PHOTO_TARGET_ROI_BOTTOM; y++)
    {
        if((target_pixel(cx, y) == IMAGE_WHITE) && (target_pixel(cx, y + 1) == IMAGE_BLACK))
        {
            bottom_edge = y;
            break;
        }
    }

    if((0 == top_edge) || (0 == bottom_edge) || (bottom_edge <= top_edge))
    {
        return 0;
    }

    *top = top_edge;
    *bottom = bottom_edge;
    return 1;
}

static uint8 candidate_valid(uint8 left, uint8 right, uint8 top, uint8 bottom, uint8 *cx, uint8 *cy)
{
    uint8 width;
    uint8 height;
    uint8 center_x;
    uint8 center_y;

    width = right - left + 1;
    height = bottom - top + 1;

    if(!in_range_u8(width, PHOTO_TARGET_INNER_W_MIN, PHOTO_TARGET_INNER_W_MAX))
    {
        return 0;
    }

    if(!in_range_u8(height, PHOTO_TARGET_INNER_H_MIN, PHOTO_TARGET_INNER_H_MAX))
    {
        return 0;
    }

    if(abs_diff_u8(width, height) > PHOTO_TARGET_ASPECT_DIFF_MAX)
    {
        return 0;
    }

    center_x = (left + right) >> 1;
    center_y = (top + bottom) >> 1;

    if(target_pixel(center_x, center_y) != IMAGE_WHITE)
    {
        return 0;
    }

    if((center_y < PHOTO_TARGET_ROI_TOP) || (center_y > PHOTO_TARGET_ROI_BOTTOM))
    {
        return 0;
    }

    if((center_x <= l_border[center_y] + PHOTO_TARGET_ROAD_MARGIN)
    || (center_x >= r_border[center_y] - PHOTO_TARGET_ROAD_MARGIN))
    {
        return 0;
    }

    *cx = center_x;
    *cy = center_y;
    photo_target_w = width;
    photo_target_h = height;
    return 1;
}

void photo_target_update(uint8 *gray_image)
{
    uint8 row;
    uint8 left;
    uint8 right;
    uint8 top;
    uint8 bottom;
    uint8 cx;
    uint8 cy;
    uint8 found;
    uint16 best_score;
    uint16 score;
    uint8 best_x;
    uint8 best_y;
    uint8 best_w;
    uint8 best_h;

    found = 0;
    best_score = 0xFFFF;
    best_x = 0;
    best_y = 0;
    best_w = 0;
    best_h = 0;
    photo_target_candidate = 0;
    photo_target_aligned = 0;

    if(NULL == gray_image)
    {
        photo_target_valid = 0;
        photo_target_stable = 0;
        return;
    }

    target_gray_image = gray_image;
    target_threshold = (image_threshold > PHOTO_TARGET_THRESHOLD_OFFSET)
        ? (image_threshold - PHOTO_TARGET_THRESHOLD_OFFSET) : 0;

    if(!image_valid)
    {
        photo_target_valid = 0;
        photo_target_stable = 0;
        return;
    }

    for(row = PHOTO_TARGET_ROI_TOP; row <= PHOTO_TARGET_ROI_BOTTOM; row += 2)
    {
        if(!find_horizontal_inner_edges(row, &left, &right))
        {
            continue;
        }

        cx = (left + right) >> 1;
        cy = row;
        if(!find_vertical_inner_edges(cx, cy, &top, &bottom))
        {
            continue;
        }

        if(!candidate_valid(left, right, top, bottom, &cx, &cy))
        {
            continue;
        }

        score = (uint16)abs_diff_u8(cx, PHOTO_TARGET_AIM_X) + (uint16)abs_diff_u8(cy, PHOTO_TARGET_AIM_Y);
        if(score < best_score)
        {
            best_score = score;
            best_x = cx;
            best_y = cy;
            best_w = photo_target_w;
            best_h = photo_target_h;
            found = 1;
        }
    }

    if(found)
    {
        photo_target_candidate = 1;
        lost_count = 0;
        photo_target_x = best_x;
        photo_target_y = best_y;
        photo_target_w = best_w;
        photo_target_h = best_h;

        if((photo_target_stable > 0)
        && (abs_diff_u8(best_x, last_x) <= PHOTO_TARGET_CENTER_JUMP_MAX)
        && (abs_diff_u8(best_y, last_y) <= PHOTO_TARGET_CENTER_JUMP_MAX))
        {
            if(photo_target_stable < 255)
            {
                photo_target_stable++;
            }
        }
        else
        {
            photo_target_stable = 1;
        }

        last_x = best_x;
        last_y = best_y;
        photo_target_valid = (uint8)(photo_target_stable >= PHOTO_TARGET_STABLE_FRAMES);
        photo_target_aligned = target_center_aligned(best_x, best_y);

        if(photo_target_valid && photo_target_aligned && !fired_latch)
        {
            fire_request = 1;
            fired_latch = 1;
        }
    }
    else
    {
        photo_target_valid = 0;
        photo_target_stable = 0;
        lost_count++;
        if(lost_count >= PHOTO_TARGET_RESET_FRAMES)
        {
            lost_count = PHOTO_TARGET_RESET_FRAMES;
            fired_latch = 0;
        }
    }
}

uint8 photo_target_consume_fire_request(void)
{
    uint8 request;

    request = fire_request;
    fire_request = 0;
    return request;
}

void photo_target_reset_detection(void)
{
    photo_target_valid = 0;
    photo_target_candidate = 0;
    photo_target_aligned = 0;
    photo_target_stable = 0;
    photo_target_x = 0;
    photo_target_y = 0;
    photo_target_w = 0;
    photo_target_h = 0;
    last_x = 0;
    last_y = 0;
    lost_count = 0;
    fire_request = 0;
}




