#include "image.h"

uint8 image_threshold = 0;
uint8 image_valid = 0;
uint8 track_confidence = 0;
uint8 track_valid_rows = 0;
uint8 track_state = TRACK_STATE_LOST;
volatile uint8 roundabout_state = ROUNDABOUT_NONE;
uint8 roundabout_confidence = 0;
uint8 roundabout_hole_rows = 0;
uint8 roundabout_hole_width = 0;
uint8 roundabout_hole_x = 0;
uint8 roundabout_hole_y = 0;
uint8 roundabout_corner_x = 0;
uint8 roundabout_corner_y = 0;
volatile int32 roundabout_turn_raw_sum = 0;
volatile uint16 roundabout_turn_angle_x10 = 0;
int16 roundabout_gyro_z_bias = 0;
uint8 roundabout_imu_ready = 0;

uint8 far bin_image[IMAGE_H][IMAGE_W];
uint8 l_border[IMAGE_H];
uint8 r_border[IMAGE_H];
uint8 center_line[IMAGE_H];
uint8 debug_l_border_raw[IMAGE_H];
uint8 debug_r_border_raw[IMAGE_H];
uint8 debug_center_line_raw[IMAGE_H];
static uint8 center_line_raw[IMAGE_H];
static uint8 l_border_found[IMAGE_H];
static uint8 r_border_found[IMAGE_H];
static uint8 roundabout_l_border_search[IMAGE_H];
static uint8 roundabout_r_border_search[IMAGE_H];
static uint8 roundabout_pre_enter_frames = 0;
static volatile uint16 roundabout_left_enter_force_ticks = 0;
static volatile uint16 roundabout_exit_force_ticks = 0;
static uint8 roundabout_exit_force_started = 0;
static uint8 roundabout_beep_frames = 0;
static uint8 roundabout_beep_inited = 0;
static uint8 roundabout_imu_integrating = 0;

//#define ROUNDABOUT_PRE_ENTER_GAP_EXIT     (8)
//#define ROUNDABOUT_PRE_ENTER_MIN_FRAMES   (3)
//#define ROUNDABOUT_PRE_ENTER_MAX_FRAMES   (45)

#define ROUNDABOUT_ENTER_CORNER_TOP       (65)
#define ROUNDABOUT_ENTER_CORNER_BOTTOM    (90)
#define ROUNDABOUT_ENTER_CTRL_TOP         (80)
#define ROUNDABOUT_ENTER_CTRL_BOTTOM      (100)
#define ROUNDABOUT_CORNER_MIN_X           (17)
#define ROUNDABOUT_CORNER_MAX_X           (130)
#define ROUNDABOUT_CORNER_SLOPE_MIN       (2)
#define ROUNDABOUT_CORNER_CENTER_X        (IMAGE_W / 2)
#define ROUNDABOUT_LEFT_ENTER_FORCE_TIME_MS (700)
#define ROUNDABOUT_LEFT_ENTER_FORCE_TICKS   (ROUNDABOUT_LEFT_ENTER_FORCE_TIME_MS / 5)
#define ROUNDABOUT_LEFT_ENTER_FORCE_ERROR   (-70)
#define ROUNDABOUT_PRE_ENTER_TO_ENTER_FRAMES (25)//8
#define ROUNDABOUT_BEEP_FRAMES              (60)
#define ROUNDABOUT_BEEP_PIN_MASK            (1 << 5)
#define ROUNDABOUT_GYRO_Z_BIAS_FIXED         (-2)
#define ROUNDABOUT_GYRO_DEADZONE_RAW         (14)
#define ROUNDABOUT_EXIT_FORCE_TIME_MS         (700)
#define ROUNDABOUT_EXIT_FORCE_TICKS           (ROUNDABOUT_EXIT_FORCE_TIME_MS / 5)
// raw / 14.3 deg/s * 0.005 s: 230 degrees = 657800 accumulated raw samples.
#define ROUNDABOUT_EXIT_FORCE_START_RAW_SUM   (657800L)
// raw / 14.3 deg/s * 0.005 s: 300 degrees = 858000 accumulated raw samples.
#define ROUNDABOUT_EXIT_RAW_SUM              (858000L)

static const uint8 roundabout_width_row_table[] =
{
    13, 16, 20, 25, 29, 36, 39, 43, 49, 55,
    59, 65, 71, 76, 82, 87, 93, 98, 103
};

static const uint8 roundabout_width_value_table[] =
{
    49, 53, 59, 66, 71, 81, 85, 91, 99, 108,
    113, 121, 130, 137, 145, 153, 161, 167, 174
};

static uint8 white_col_height[IMAGE_W];

static uint8 start_point_l[2];
static uint8 start_point_r[2];

static uint8 points_l[IMAGE_SEARCH_POINTS][2];
static uint8 points_r[IMAGE_SEARCH_POINTS][2];
static uint8 dir_l[IMAGE_SEARCH_POINTS];
static uint8 dir_r[IMAGE_SEARCH_POINTS];
static uint16 data_stastics_l = 0;
static uint16 data_stastics_r = 0;
static uint16 hist[256];

static int16 image_abs_int16(int16 value)
{
    if(value >= 0)
    {
        return value;
    }
    return -value;
}

static uint8 limit_u8(int16 value, uint8 min, uint8 max)
{
    if(value < min)
    {
        return min;
    }
    if(value > max)
    {
        return max;
    }
    return (uint8)value;
}

static uint8 image_row_width_valid(uint8 row)
{
    uint8 width;

    if((row < IMAGE_VALID_ROW_TOP) || (row > IMAGE_VALID_ROW_BOTTOM))
    {
        return 0;
    }

    if(r_border[row] <= l_border[row])
    {
        return 0;
    }

    width = r_border[row] - l_border[row];
    return (uint8)((width >= IMAGE_ROAD_WIDTH_MIN) && (width <= IMAGE_ROAD_WIDTH_MAX));
}

static void image_update_track_status(void)
{
    uint8 row;
    uint8 sample_rows;
    uint8 wide_rows;
    uint8 lost_rows;
    uint8 width;

    sample_rows = 0;
    wide_rows = 0;
    lost_rows = 0;
    track_valid_rows = 0;
    track_confidence = 0;
    track_state = TRACK_STATE_LOST;

    if(!image_valid)
    {
        return;
    }

    for(row = 60; row <= IMAGE_VALID_ROW_BOTTOM; row += 5)
    {
        sample_rows++;

        if(r_border[row] <= l_border[row])
        {
            lost_rows++;
            continue;
        }

        width = r_border[row] - l_border[row];
        if((width >= IMAGE_ROAD_WIDTH_MIN) && (width <= IMAGE_ROAD_WIDTH_MAX))
        {
            track_valid_rows++;
        }
        else if(width > IMAGE_ROAD_WIDTH_MAX)
        {
            wide_rows++;
        }
        else
        {
            lost_rows++;
        }
    }

    if(sample_rows == 0)
    {
        return;
    }

    track_confidence = (uint8)((uint16)track_valid_rows * 100 / sample_rows);

    if(track_valid_rows >= (sample_rows * 2 / 3))
    {
        track_state = TRACK_STATE_NORMAL;
    }
    else if(wide_rows >= (sample_rows / 3))
    {
        track_state = TRACK_STATE_CROSS;
    }
    else if((track_valid_rows > 0) && (lost_rows < (sample_rows * 2 / 3)))
    {
        track_state = TRACK_STATE_WIDE;
    }
    else
    {
        track_state = TRACK_STATE_LOST;
    }
}

static int16 limit_int16(int16 value, int16 min, int16 max)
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

static uint8 otsu_threshold(uint8 *image, uint16 width, uint16 height)
{
    uint16 x;
    uint16 y;
    uint16 min_value;
    uint16 max_value;
    uint32 amount;
    uint32 pixel_sum;
    uint32 pixel_back;
    uint32 pixel_sum_back;
    uint32 pixel_fore;
    float mean_back;
    float mean_fore;
    float mean_diff;
    float sigma;
    float sigma_max;
    uint8 threshold;

    for(x = 0; x < 256; x++)
    {
        hist[x] = 0;
    }

    for(y = 0; y < height; y++)
    {
        for(x = 0; x < width; x++)
        {
            hist[image[y * width + x]]++;
        }
    }

    min_value = 0;
    while((min_value < 255) && (hist[min_value] == 0))
    {
        min_value++;
    }

    max_value = 255;
    while((max_value > min_value) && (hist[max_value] == 0))
    {
        max_value--;
    }

    if(max_value == min_value)
    {
        return (uint8)max_value;
    }

    amount = 0;
    pixel_sum = 0;
    for(y = min_value; y <= max_value; y++)
    {
        amount += hist[y];
        pixel_sum += (uint32)hist[y] * y;
    }

    pixel_back = 0;
    pixel_sum_back = 0;
    sigma_max = 0.0f;
    threshold = (uint8)((min_value + max_value) >> 1);

    for(y = min_value; y < max_value; y++)
    {
        pixel_back += hist[y];
        if(pixel_back == 0)
        {
            continue;
        }

        pixel_fore = amount - pixel_back;
        if(pixel_fore == 0)
        {
            break;
        }

        pixel_sum_back += (uint32)hist[y] * y;
        mean_back = (float)pixel_sum_back / (float)pixel_back;
        mean_fore = (float)(pixel_sum - pixel_sum_back) / (float)pixel_fore;
        mean_diff = mean_back - mean_fore;
        sigma = (float)pixel_back * (float)pixel_fore * mean_diff * mean_diff;

        if(sigma > sigma_max)
        {
            sigma_max = sigma;
            threshold = (uint8)y;
        }
    }

    return threshold;
}

static void turn_to_bin(uint8 *image) //�Ҷ�ͼת��ֵͼ
{
    uint8 i;
    uint8 j;

    image_threshold = otsu_threshold(image, IMAGE_W, IMAGE_H);

    for(i = 0; i < IMAGE_H; i++)
    {
        for(j = 0; j < IMAGE_W; j++)
        {
            if(image[i * IMAGE_W + j] > image_threshold)
            {
                bin_image[i][j] = IMAGE_WHITE;
            }
            else
            {
                bin_image[i][j] = IMAGE_BLACK;
            }
        }
    }
}

static void image_filter(void) //��ֵͼ�˲�
{
    uint8 i;
    uint8 j;
    uint16 num;

    for(i = 1; i < IMAGE_H - 1; i++)
    {
        for(j = 1; j < IMAGE_W - 1; j++)
        {
            num = bin_image[i - 1][j - 1] + bin_image[i - 1][j] + bin_image[i - 1][j + 1]
                + bin_image[i][j - 1] + bin_image[i][j + 1]
                + bin_image[i + 1][j - 1] + bin_image[i + 1][j] + bin_image[i + 1][j + 1];

            if((num >= 255 * 5) && (bin_image[i][j] == IMAGE_BLACK))
            {
                bin_image[i][j] = IMAGE_WHITE;
            }
            else if((num <= 255 * 2) && (bin_image[i][j] == IMAGE_WHITE))
            {
                bin_image[i][j] = IMAGE_BLACK;
            }
        }
    }
}

static void image_draw_rectan(void) //��ͼ�񻭺�ɫ�߿�
{
    uint8 i;

    for(i = 0; i < IMAGE_H; i++)
    {
        bin_image[i][0] = IMAGE_BLACK;
        bin_image[i][1] = IMAGE_BLACK;
        bin_image[i][IMAGE_W - 1] = IMAGE_BLACK;
        bin_image[i][IMAGE_W - 2] = IMAGE_BLACK;
    }

    for(i = 0; i < IMAGE_W; i++)
    {
        bin_image[0][i] = IMAGE_BLACK;
        bin_image[1][i] = IMAGE_BLACK;
    }
}

static uint8 get_start_point(uint8 start_row) 
{
    uint8 i;
    uint8 l_found;
    uint8 r_found;

    l_found = 0;
    r_found = 0;
    start_point_l[0] = 0;
    start_point_l[1] = 0;
    start_point_r[0] = 0;
    start_point_r[1] = 0;

    for(i = IMAGE_W / 2; i > IMAGE_BORDER_MIN; i--)
    {
        if((bin_image[start_row][i] == IMAGE_WHITE) && (bin_image[start_row][i - 1] == IMAGE_BLACK))
        {
            start_point_l[0] = i;
            start_point_l[1] = start_row;
            l_found = 1;
            break;
        }
    }

    for(i = IMAGE_W / 2; i < IMAGE_BORDER_MAX; i++)
    {
        if((bin_image[start_row][i] == IMAGE_WHITE) && (bin_image[start_row][i + 1] == IMAGE_BLACK))
        {
            start_point_r[0] = i;
            start_point_r[1] = start_row;
            r_found = 1;
            break;
        }
    }

    return (uint8)(l_found && r_found);
}

static void search_l_r(uint16 break_flag, uint8 l_start_x, uint8 l_start_y, uint8 r_start_x, uint8 r_start_y, uint8 *highest) //�������ر߽����ߣ���������ͬʱ�������������
{
    static const int8 seeds_l[8][2] = {{0, 1}, {-1, 1}, {-1, 0}, {-1, -1}, {0, -1}, {1, -1}, {1, 0}, {1, 1}};
    static const int8 seeds_r[8][2] = {{0, 1}, {1, 1}, {1, 0}, {1, -1}, {0, -1}, {-1, -1}, {-1, 0}, {-1, 1}};
    uint8 center_l[2];
    uint8 center_r[2];
    uint8 temp_l[8][2];
    uint8 temp_r[8][2];
    uint8 search_l[8][2];
    uint8 search_r[8][2];
    uint8 index_l;
    uint8 index_r;
    uint8 i;
    uint8 j;
    uint16 l_count;
    uint16 r_count;
    int16 sx;
    int16 sy;

    l_count = 0;
    r_count = 0;
    center_l[0] = l_start_x;
    center_l[1] = l_start_y;
    center_r[0] = r_start_x;
    center_r[1] = r_start_y;
    *highest = 0;

    while(break_flag--)
    {
        if((l_count >= IMAGE_SEARCH_POINTS) || (r_count >= IMAGE_SEARCH_POINTS))
        {
            break;
        }

        points_l[l_count][0] = center_l[0];
        points_l[l_count][1] = center_l[1];
        points_r[r_count][0] = center_r[0];
        points_r[r_count][1] = center_r[1];

        for(i = 0; i < 8; i++)
        {
            sx = (int16)center_l[0] + seeds_l[i][0];
            sy = (int16)center_l[1] + seeds_l[i][1];
            search_l[i][0] = limit_u8(sx, IMAGE_BORDER_MIN, IMAGE_BORDER_MAX);
            search_l[i][1] = limit_u8(sy, 1, IMAGE_H - 2);

            sx = (int16)center_r[0] + seeds_r[i][0];
            sy = (int16)center_r[1] + seeds_r[i][1];
            search_r[i][0] = limit_u8(sx, IMAGE_BORDER_MIN, IMAGE_BORDER_MAX);
            search_r[i][1] = limit_u8(sy, 1, IMAGE_H - 2);

            temp_l[i][0] = 0;
            temp_l[i][1] = 0;
            temp_r[i][0] = 0;
            temp_r[i][1] = 0;
        }

        index_l = 0;
        for(i = 0; i < 8; i++)
        {
            if((bin_image[search_l[i][1]][search_l[i][0]] == IMAGE_BLACK)
            && (bin_image[search_l[(i + 1) & 7][1]][search_l[(i + 1) & 7][0]] == IMAGE_WHITE))
            {
                temp_l[index_l][0] = search_l[i][0];
                temp_l[index_l][1] = search_l[i][1];
                index_l++;
                dir_l[l_count] = i;
            }
        }

        if(index_l)
        {
            center_l[0] = temp_l[0][0];
            center_l[1] = temp_l[0][1];
            for(j = 1; j < index_l; j++)
            {
                if(center_l[1] > temp_l[j][1])
                {
                    center_l[0] = temp_l[j][0];
                    center_l[1] = temp_l[j][1];
                }
            }
        }
        else
        {
            break;
        }

        index_r = 0;
        for(i = 0; i < 8; i++)
        {
            if((bin_image[search_r[i][1]][search_r[i][0]] == IMAGE_BLACK)
            && (bin_image[search_r[(i + 1) & 7][1]][search_r[(i + 1) & 7][0]] == IMAGE_WHITE))
            {
                temp_r[index_r][0] = search_r[i][0];
                temp_r[index_r][1] = search_r[i][1];
                index_r++;
                dir_r[r_count] = i;
            }
        }

        if(index_r)
        {
            center_r[0] = temp_r[0][0];
            center_r[1] = temp_r[0][1];
            for(j = 1; j < index_r; j++)
            {
                if(center_r[1] > temp_r[j][1])
                {
                    center_r[0] = temp_r[j][0];
                    center_r[1] = temp_r[j][1];
                }
            }
        }
        else
        {
            break;
        }

        l_count++;
        r_count++;

        if((image_abs_int16((int16)center_r[0] - center_l[0]) < 2)
        && (image_abs_int16((int16)center_r[1] - center_l[1]) < 2))
        {
            *highest = (center_l[1] + center_r[1]) >> 1;
            break;
        }
    }

    data_stastics_l = l_count;
    data_stastics_r = r_count;
}

static void get_left(uint16 total_l) //�ӵ㼯��ȡÿһ�б��ߣ���ɢ��ת��Ϊ�߽�
{
    uint8 i;
    uint16 j;
    uint8 row;

    for(i = 0; i < IMAGE_H; i++)
    {
        l_border[i] = IMAGE_BORDER_MIN;
        l_border_found[i] = 0;
    }

    row = IMAGE_VALID_ROW_BOTTOM;
    for(j = 0; j < total_l; j++)
    {
        if(points_l[j][1] == row)
        {
            l_border[row] = limit_u8((int16)points_l[j][0] + 1, IMAGE_BORDER_MIN, IMAGE_BORDER_MAX);
            l_border_found[row] = 1;
            if(row == 0)
            {
                break;
            }
            row--;
        }
    }
}

static void get_right(uint16 total_r)
{
    uint8 i;
    uint16 j;
    uint8 row;

    for(i = 0; i < IMAGE_H; i++)
    {
        r_border[i] = IMAGE_BORDER_MAX;
        r_border_found[i] = 0;
    }

    row = IMAGE_VALID_ROW_BOTTOM;
    for(j = 0; j < total_r; j++)
    {
        if(points_r[j][1] == row)
        {
            r_border[row] = limit_u8((int16)points_r[j][0] - 1, IMAGE_BORDER_MIN, IMAGE_BORDER_MAX);
            r_border_found[row] = 1;
            if(row == 0)
            {
                break;
            }
            row--;
        }
    }
}

static uint8 image_count_white_column(uint8 col)
{
    int16 row;
    uint8 count;

    count = 0;
    for(row = IMAGE_VALID_ROW_BOTTOM; row >= IMAGE_VALID_ROW_TOP; row--)
    {
        if(bin_image[row][col] != IMAGE_WHITE)
        {
            break;
        }
        count++;
    }

    return count;
}

static uint8 find_longest_white_columns(uint8 *left_col, uint8 *left_height, uint8 *right_col, uint8 *right_height)
{
    int16 col;
    uint8 height;

    *left_col = IMAGE_W / 2;
    *right_col = IMAGE_W / 2;
    *left_height = 0;
    *right_height = 0;

    for(col = 0; col < IMAGE_W; col++)
    {
        white_col_height[col] = 0;
    }

    for(col = IMAGE_BORDER_MIN + 2; col <= IMAGE_BORDER_MAX - 2; col += IMAGE_WHITE_COLUMN_STEP)
    {
        height = image_count_white_column((uint8)col);
        white_col_height[col] = height;
        if(height > *left_height)
        {
            *left_height = height;
            *left_col = (uint8)col;
        }
    }

    for(col = IMAGE_BORDER_MAX - 2; col >= IMAGE_BORDER_MIN + 2; col -= IMAGE_WHITE_COLUMN_STEP)
    {
        height = image_count_white_column((uint8)col);
        white_col_height[col] = height;
        if(height > *right_height)
        {
            *right_height = height;
            *right_col = (uint8)col;
        }
    }

    return (uint8)((*left_height >= IMAGE_WHITE_COLUMN_MIN) && (*right_height >= IMAGE_WHITE_COLUMN_MIN));
}

static uint8 find_left_boundary_on_row(uint8 row, uint8 start_col, uint8 *border)
{
    int16 col;

    for(col = start_col; col >= IMAGE_BORDER_MIN + 2; col--)
    {
        if((bin_image[row][col] == IMAGE_WHITE)
        && (bin_image[row][col - 1] == IMAGE_BLACK)
        && (bin_image[row][col - 2] == IMAGE_BLACK))
        {
            *border = (uint8)col;
            return 1;
        }
    }

    *border = IMAGE_BORDER_MIN;
    return 0;
}

static uint8 find_right_boundary_on_row(uint8 row, uint8 start_col, uint8 *border)
{
    int16 col;

    for(col = start_col; col <= IMAGE_BORDER_MAX - 2; col++)
    {
        if((bin_image[row][col] == IMAGE_WHITE)
        && (bin_image[row][col + 1] == IMAGE_BLACK)
        && (bin_image[row][col + 2] == IMAGE_BLACK))
        {
            *border = (uint8)col;
            return 1;
        }
    }

    *border = IMAGE_BORDER_MAX;
    return 0;
}

static uint8 search_longest_white_column_borders(void)
{
    int16 row;
    int16 search_top;
    uint8 left_col;
    uint8 right_col;
    uint8 left_height;
    uint8 right_height;
    uint8 search_height;
    uint8 border;

    if(!find_longest_white_columns(&left_col, &left_height, &right_col, &right_height))
    {
        return 0;
    }

    search_height = left_height;
    if(right_height < search_height)
    {
        search_height = right_height;
    }

    search_top = (int16)IMAGE_VALID_ROW_BOTTOM - search_height + 1;
    if(search_top < IMAGE_VALID_ROW_TOP)
    {
        search_top = IMAGE_VALID_ROW_TOP;
    }

    data_stastics_l = 0;
    data_stastics_r = 0;
    for(row = IMAGE_VALID_ROW_BOTTOM; row >= search_top; row--)
    {
        find_left_boundary_on_row((uint8)row, left_col, &border);
        l_border[row] = border;
        l_border_found[row] = 1;
        data_stastics_l++;

        find_right_boundary_on_row((uint8)row, right_col, &border);
        r_border[row] = border;
        r_border_found[row] = 1;
        data_stastics_r++;
    }

    return 1;
}

static void roundabout_reset_detection(void)
{
    roundabout_confidence = 0;
    roundabout_hole_rows = 0;
    roundabout_hole_width = 0;
    roundabout_hole_x = 0;
    roundabout_hole_y = 0;
    roundabout_corner_x = 0;
    roundabout_corner_y = 0;
}

static uint8 roundabout_raw_row_valid(uint8 row)
{
    uint8 width;
    uint8 left;
    uint8 right;

    left = roundabout_l_border_search[row];
    right = roundabout_r_border_search[row];

    if((left <= IMAGE_BORDER_MIN) || (right >= IMAGE_BORDER_MAX))
    {
        return 0;
    }
    if(right <= left)
    {
        return 0;
    }

    width = right - left;
    return (uint8)((width >= IMAGE_ROAD_WIDTH_MIN) && (width <= IMAGE_ROAD_WIDTH_MAX));
}

static uint8 roundabout_count_valid_rows(uint8 start_row, uint8 end_row)
{
    uint8 row;
    uint8 count;

    count = 0;
    for(row = start_row; row <= end_row; row++)
    {
        if(roundabout_raw_row_valid(row))
        {
            count++;
        }
    }

    return count;
}

static uint8 roundabout_count_lost_rows(uint8 start_row, uint8 end_row)
{
    return (uint8)((end_row - start_row + 1) - roundabout_count_valid_rows(start_row, end_row));
}

static void roundabout_right_line_metrics(uint8 *valid_count, uint8 *jump_bad_count)
{
    uint8 row;
    uint8 prev_valid;
    uint8 prev_x;
    uint8 diff;

    *valid_count = 0;
    *jump_bad_count = 0;
    prev_valid = 0;
    prev_x = 0;

    for(row = 50; row <= 118; row += 2)
    {
        if(roundabout_raw_row_valid(row))
        {
            (*valid_count)++;
            if(prev_valid)
            {
                if(roundabout_r_border_search[row] > prev_x)
                {
                    diff = roundabout_r_border_search[row] - prev_x;
                }
                else
                {
                    diff = prev_x - roundabout_r_border_search[row];
                }

                if(diff > 12)
                {
                    (*jump_bad_count)++;
                }
            }
            prev_x = roundabout_r_border_search[row];
            prev_valid = 1;
        }
        else
        {
            prev_valid = 0;
        }
    }
}

static uint8 roundabout_find_left_row_pattern(void)
{
    uint8 top_valid;
    uint8 gap_lost;
    uint8 lower_valid;
    uint8 bottom_lost;
    uint8 right_valid;
    uint8 right_jump_bad;

    top_valid = roundabout_count_valid_rows(10, 26);
    gap_lost = roundabout_count_lost_rows(27, 66);
    lower_valid = roundabout_count_valid_rows(67, 118);
    bottom_lost = roundabout_count_lost_rows(105, 118);
    roundabout_right_line_metrics(&right_valid, &right_jump_bad);

    // Reuse the existing diagnostic channels for this first detector version.
    roundabout_hole_rows = gap_lost;
    roundabout_hole_width = lower_valid;
    roundabout_hole_x = right_valid;
    roundabout_hole_y = right_jump_bad;

    if((top_valid >= 8)
    && (gap_lost >= 24)
    && (lower_valid >= 10)//15
    && (right_valid >= 20)
    && (right_jump_bad <= 3))
    {
        roundabout_confidence = (uint8)(top_valid + gap_lost + bottom_lost + right_valid);
        if(roundabout_confidence > 100)
        {
            roundabout_confidence = 100;
        }
        return 1;
    }

    roundabout_confidence = 0;
    return 0;
}
static uint8 roundabout_find_left_corner(void)
{
    int16 row;
    int16 dx_near;
    int16 dx_far;

    for(row = 95; row >= 40; row--)
    {
        if((row - 6) < 0)
        {
            break;
        }
        dx_near = (int16)roundabout_l_border_search[row - 3] - (int16)roundabout_l_border_search[row];
        dx_far = (int16)roundabout_l_border_search[row - 6] - (int16)roundabout_l_border_search[row - 3];

        if((roundabout_l_border_search[row] > IMAGE_BORDER_MIN + 2)
        && (dx_near > 5)
        && (dx_far > 3))
        {
            roundabout_corner_x = roundabout_l_border_search[row];
            roundabout_corner_y = (uint8)row;
            return 1;
        }
    }

    return 0;
}

static uint8 roundabout_expected_width(uint8 row)
{
    uint8 i;
    uint8 count;
    uint8 row0;
    uint8 row1;
    uint8 width0;
    uint8 width1;
    uint16 span;
    uint16 delta;

    count = (uint8)(sizeof(roundabout_width_row_table) / sizeof(roundabout_width_row_table[0]));

    if(row <= roundabout_width_row_table[0])
    {
        return roundabout_width_value_table[0];
    }

    for(i = 1; i < count; i++)
    {
        if(row <= roundabout_width_row_table[i])
        {
            row0 = roundabout_width_row_table[i - 1];
            row1 = roundabout_width_row_table[i];
            width0 = roundabout_width_value_table[i - 1];
            width1 = roundabout_width_value_table[i];
            span = row1 - row0;
            delta = (uint16)(width1 - width0) * (uint16)(row - row0);
            return (uint8)(width0 + ((delta + (span >> 1)) / span));
        }
    }

    return roundabout_width_value_table[count - 1];
}

static uint8 roundabout_right_x_valid(uint8 x)
{
    return (uint8)((x > (IMAGE_W / 2)) && (x < IMAGE_BORDER_MAX));
}

static void roundabout_beep_init(void)
{
    if(roundabout_beep_inited)
    {
        return;
    }

    P6M1 &= ~ROUNDABOUT_BEEP_PIN_MASK;
    P6M0 |= ROUNDABOUT_BEEP_PIN_MASK;
    P6 &= ~ROUNDABOUT_BEEP_PIN_MASK;
    roundabout_beep_inited = 1;
}

static void roundabout_beep_start(void)
{
    roundabout_beep_init();
    roundabout_beep_frames = ROUNDABOUT_BEEP_FRAMES;
    P6 |= ROUNDABOUT_BEEP_PIN_MASK;
}

static void roundabout_beep_update(void)
{
    roundabout_beep_init();

    if(roundabout_beep_frames > 0)
    {
        roundabout_beep_frames--;
        P6 |= ROUNDABOUT_BEEP_PIN_MASK;
    }
    else
    {
        P6 &= ~ROUNDABOUT_BEEP_PIN_MASK;
    }
}

uint8 image_roundabout_imu_init(void)
{
    roundabout_imu_ready = 0;
    roundabout_imu_integrating = 0;
    roundabout_turn_raw_sum = 0;
    roundabout_turn_angle_x10 = 0;

    if(imu660rb_init())
    {
        return 1;
    }

    // Short roundabout integration uses the measured fixed zero offset, so
    // startup does not wait for a stationary multi-sample calibration.
    roundabout_gyro_z_bias = ROUNDABOUT_GYRO_Z_BIAS_FIXED;
    roundabout_imu_ready = 1;
    return 0;
}

void image_roundabout_imu_tick_5ms(void)
{
    int16 corrected;
    int32 next_sum;

    if(!roundabout_imu_ready)
    {
        return;
    }

    if(roundabout_state != ROUNDABOUT_LEFT_ENTER)
    {
        roundabout_imu_integrating = 0;
        return;
    }

    // The sensor is initialized at startup, but register reads are performed
    // only while stage 3 is actively integrating the roundabout turn.
    imu660rb_get_gyro();

    if(roundabout_left_enter_force_ticks > 0)
    {
        roundabout_left_enter_force_ticks--;
    }
    if(roundabout_exit_force_ticks > 0)
    {
        roundabout_exit_force_ticks--;
    }

    if(!roundabout_imu_integrating)
    {
        roundabout_turn_raw_sum = 0;
        roundabout_turn_angle_x10 = 0;
        roundabout_imu_integrating = 1;
    }

    corrected = (int16)(imu660rb_gyro_z - roundabout_gyro_z_bias);
    if((corrected > -ROUNDABOUT_GYRO_DEADZONE_RAW)
    && (corrected < ROUNDABOUT_GYRO_DEADZONE_RAW))
    {
        corrected = 0;
    }

    // This installation reports left turns as negative gyro Z.
    next_sum = roundabout_turn_raw_sum - corrected;
    if(next_sum < 0)
    {
        next_sum = 0;
    }
    roundabout_turn_raw_sum = next_sum;
    roundabout_turn_angle_x10 = (uint16)(next_sum / 286L);

    if(!roundabout_exit_force_started
    && (next_sum >= ROUNDABOUT_EXIT_FORCE_START_RAW_SUM))
    {
        roundabout_exit_force_started = 1;
        roundabout_exit_force_ticks = ROUNDABOUT_EXIT_FORCE_TICKS;
    }

    if((next_sum >= ROUNDABOUT_EXIT_RAW_SUM)
    && roundabout_exit_force_started
    && (roundabout_exit_force_ticks == 0))
    {
        roundabout_state = ROUNDABOUT_LEFT_EXIT;
        roundabout_imu_integrating = 0;
    }
}

static void roundabout_apply_pre_enter_right_reference(void)
{
    int16 row;
    int16 left;
    int16 center;
    uint8 right;
    uint8 width;

    for(row = IMAGE_VALID_ROW_TOP; row <= IMAGE_VALID_ROW_BOTTOM; row++)
    {
        right = debug_r_border_raw[row];
        if(!roundabout_right_x_valid(right))
        {
            right = r_border[row];
        }
        if(!roundabout_right_x_valid(right))
        {
            continue;
        }

        width = roundabout_expected_width((uint8)row);
        left = (int16)right - (int16)width;
        left = limit_int16(left, IMAGE_BORDER_MIN, IMAGE_BORDER_MAX);
        if(left >= right)
        {
            continue;
        }

        center = (int16)right - ((int16)width >> 1);
        center = limit_int16(center, left, right);

        l_border[row] = (uint8)left;
        r_border[row] = right;
        l_border_found[row] = 1;
        r_border_found[row] = 1;

        debug_l_border_raw[row] = (uint8)left;
        debug_r_border_raw[row] = right;
        debug_center_line_raw[row] = (uint8)center;
    }
}
static uint8 roundabout_left_x_valid(uint8 x)
{
    return (uint8)((x > IMAGE_BORDER_MIN + 2) && (x < IMAGE_BORDER_MAX - 2));
}

static uint8 roundabout_left_average_x(uint8 start_row, uint8 end_row, int16 *average_x)
{
    uint8 row;
    uint8 count;
    int16 sum;
    uint8 x;

    count = 0;
    sum = 0;
    for(row = start_row; row <= end_row; row++)
    {
        x = roundabout_l_border_search[row];
        if(roundabout_left_x_valid(x))
        {
            sum += x;
            count++;
        }
    }

    if(count < 3)
    {
        return 0;
    }

    *average_x = sum / count;
    return 1;
}

static uint8 roundabout_find_enter_corner(void)
{
    int16 row;
    int16 before_avg;
    int16 after_avg;
    int16 x;
    int16 center_diff;
    int16 best_center_diff;
    int16 best_x;
    uint8 best_row;

    best_center_diff = 32767;
    best_x = -1;
    best_row = 0;

    for(row = ROUNDABOUT_ENTER_CORNER_TOP; row <= ROUNDABOUT_ENTER_CORNER_BOTTOM; row++)
    {
        x = roundabout_l_border_search[row];
        if((x < ROUNDABOUT_CORNER_MIN_X) || (x > ROUNDABOUT_CORNER_MAX_X))
        {
            continue;
        }

        if(!roundabout_left_average_x((uint8)(row - 10), (uint8)(row - 4), &before_avg))
        {
            continue;
        }
        if(!roundabout_left_average_x((uint8)(row + 4), (uint8)(row + 10), &after_avg))
        {
            continue;
        }

        // As y increases downward, the left boundary x should rise to this
        // peak and then fall. This peak is the inlet corner we want.
        if(((x - before_avg) >= ROUNDABOUT_CORNER_SLOPE_MIN)
        && ((x - after_avg) >= ROUNDABOUT_CORNER_SLOPE_MIN))
        {
            if(x > ROUNDABOUT_CORNER_CENTER_X)
            {
                center_diff = x - ROUNDABOUT_CORNER_CENTER_X;
            }
            else
            {
                center_diff = ROUNDABOUT_CORNER_CENTER_X - x;
            }

            if((center_diff < best_center_diff)
            || ((center_diff == best_center_diff) && (x > best_x)))
            {
                best_center_diff = center_diff;
                best_x = x;
                best_row = (uint8)row;
            }
        }
    }

    if(best_x >= 0)
    {
        roundabout_corner_x = (uint8)best_x;
        roundabout_corner_y = best_row;
        return 1;
    }

    return 0;
}

static void roundabout_update_detection(void)
{
    uint8 pattern_found;
    uint8 corner_found;
    uint8 enter_corner_found;

    roundabout_reset_detection();
    pattern_found = roundabout_find_left_row_pattern();
    corner_found = roundabout_find_left_corner();
    enter_corner_found = roundabout_find_enter_corner();

    if(roundabout_state == ROUNDABOUT_LEFT_PRE_ENTER)
    {
        if(roundabout_pre_enter_frames < 255)
        {
            roundabout_pre_enter_frames++;
        }

        if(enter_corner_found || (roundabout_pre_enter_frames >= ROUNDABOUT_PRE_ENTER_TO_ENTER_FRAMES))
        {
            roundabout_state = ROUNDABOUT_LEFT_ENTER;
            roundabout_left_enter_force_ticks = ROUNDABOUT_LEFT_ENTER_FORCE_TICKS;
            roundabout_exit_force_ticks = 0;
            roundabout_exit_force_started = 0;
        }
    }
    else if(roundabout_state == ROUNDABOUT_LEFT_ENTER)
    {
        roundabout_state = ROUNDABOUT_LEFT_ENTER;
    }
    else if((roundabout_state == ROUNDABOUT_LEFT_EXIT)
         || (roundabout_state == ROUNDABOUT_LEFT_FINISH))
    {
        // A 5 ms IMU interrupt may enter stage 4 while this camera frame is
        // being processed. Preserve terminal states for the next frame head.
    }
    else if(pattern_found)
    {
        roundabout_state = ROUNDABOUT_LEFT_PRE_ENTER;
        roundabout_pre_enter_frames = 0;
        roundabout_beep_start();
    }
    else
    {
        roundabout_state = ROUNDABOUT_NONE;
        roundabout_pre_enter_frames = 0;
    }

    if(!corner_found && !enter_corner_found)
    {
        roundabout_corner_x = 0;
        roundabout_corner_y = 0;
    }
}
static void repair_border_lines(void) //�߽��޸�
{
    int16 row;
    int16 first_row;
    int16 prev_l;
    int16 prev_r;
    int16 prev_width;
    int16 width;
    int16 center;

    first_row = -1;
    for(row = IMAGE_VALID_ROW_BOTTOM; row >= IMAGE_VALID_ROW_TOP; row--)
    {
        if(l_border_found[row] && r_border_found[row] && image_row_width_valid((uint8)row))
        {
            first_row = row;
            break;
        }
    }

    if(first_row < 0)
    {
        return;
    }

    prev_l = l_border[first_row];
    prev_r = r_border[first_row];
    prev_width = prev_r - prev_l;

    for(row = IMAGE_VALID_ROW_BOTTOM; row > first_row; row--)
    {
        l_border[row] = (uint8)prev_l;
        r_border[row] = (uint8)prev_r;
    }

    for(row = IMAGE_VALID_ROW_BOTTOM + 1; row < IMAGE_H; row++)
    {
        l_border[row] = l_border[IMAGE_VALID_ROW_BOTTOM];
        r_border[row] = r_border[IMAGE_VALID_ROW_BOTTOM];
    }

    for(row = first_row - 1; row >= IMAGE_VALID_ROW_TOP; row--)
    {
        if(!l_border_found[row])
        {
            l_border[row] = (uint8)prev_l;
        }
        else if(image_abs_int16((int16)l_border[row] - prev_l) > IMAGE_BORDER_JUMP_MAX)
        {
            l_border[row] = (uint8)limit_int16(l_border[row], prev_l - IMAGE_BORDER_JUMP_MAX, prev_l + IMAGE_BORDER_JUMP_MAX);
        }

        if(!r_border_found[row])
        {
            r_border[row] = (uint8)prev_r;
        }
        else if(image_abs_int16((int16)r_border[row] - prev_r) > IMAGE_BORDER_JUMP_MAX)
        {
            r_border[row] = (uint8)limit_int16(r_border[row], prev_r - IMAGE_BORDER_JUMP_MAX, prev_r + IMAGE_BORDER_JUMP_MAX);
        }

        if(r_border[row] <= l_border[row])
        {
            l_border[row] = (uint8)prev_l;
            r_border[row] = (uint8)prev_r;
        }
        else
        {
            width = r_border[row] - l_border[row];
            if((width < IMAGE_ROAD_WIDTH_MIN) || (width > IMAGE_ROAD_WIDTH_MAX))
            {
                center = (l_border[row] + r_border[row]) >> 1;
                l_border[row] = (uint8)limit_int16(center - (prev_width >> 1), IMAGE_BORDER_MIN, IMAGE_BORDER_MAX);
                r_border[row] = (uint8)limit_int16(l_border[row] + prev_width, IMAGE_BORDER_MIN, IMAGE_BORDER_MAX);
            }
        }

        prev_l = l_border[row];
        prev_r = r_border[row];
        prev_width = prev_r - prev_l;
    }

    for(row = IMAGE_VALID_ROW_TOP - 1; row >= 0; row--)
    {
        l_border[row] = l_border[IMAGE_VALID_ROW_TOP];
        r_border[row] = r_border[IMAGE_VALID_ROW_TOP];
    }
}

void image_process_from(uint8 *image)
{
    uint8 i;
    uint8 roundabout_terminal_advanced;

    roundabout_beep_update();

    // Advance terminal states exactly once per camera frame, independently of
    // whether this frame contains enough white road pixels for line searching.
    roundabout_terminal_advanced = 0;
    if(roundabout_state == ROUNDABOUT_LEFT_EXIT)
    {
        roundabout_beep_start();
        roundabout_state = ROUNDABOUT_LEFT_FINISH;
        roundabout_terminal_advanced = 1;
    }
    else if(roundabout_state == ROUNDABOUT_LEFT_FINISH)
    {
        roundabout_state = ROUNDABOUT_NONE;
        roundabout_terminal_advanced = 1;
    }

    image_valid = 0;
    track_confidence = 0;
    track_valid_rows = 0;
    track_state = TRACK_STATE_LOST;
    data_stastics_l = 0;
    data_stastics_r = 0;
    roundabout_reset_detection();

    for(i = 0; i < IMAGE_H; i++)
    {
        l_border[i] = IMAGE_BORDER_MIN;
        r_border[i] = IMAGE_BORDER_MAX;
        center_line[i] = IMAGE_W / 2;
        center_line_raw[i] = IMAGE_W / 2;
        debug_l_border_raw[i] = IMAGE_BORDER_MIN;
        debug_r_border_raw[i] = IMAGE_BORDER_MAX;
        debug_center_line_raw[i] = IMAGE_W / 2;
        roundabout_l_border_search[i] = IMAGE_BORDER_MIN;
        roundabout_r_border_search[i] = IMAGE_BORDER_MAX;
        l_border_found[i] = 0;
        r_border_found[i] = 0;
    }

    turn_to_bin(image);
    //image_filter();
    image_draw_rectan();

    if(search_longest_white_column_borders())
    {
        for(i = 0; i < IMAGE_H; i++)
        {
            debug_l_border_raw[i] = l_border[i];
            debug_r_border_raw[i] = r_border[i];
            debug_center_line_raw[i] = (l_border[i] + r_border[i]) >> 1;
            roundabout_l_border_search[i] = l_border[i];
            roundabout_r_border_search[i] = r_border[i];
        }

        if(!roundabout_terminal_advanced)
        {
            roundabout_update_detection();
        }

#if IMAGE_ENABLE_BORDER_REPAIR
        repair_border_lines();
#endif

        if(roundabout_state == ROUNDABOUT_LEFT_PRE_ENTER)
        {
            roundabout_apply_pre_enter_right_reference();
        }

        for(i = 0; i < IMAGE_H; i++)
        {
            center_line_raw[i] = (l_border[i] + r_border[i]) >> 1;
            if(roundabout_state == ROUNDABOUT_LEFT_PRE_ENTER)
            {
                debug_center_line_raw[i] = center_line_raw[i];
            }
        }

        center_line[0] = center_line_raw[0];
        for(i = 1; i < IMAGE_H - 1; i++)
        {
            center_line[i] = (center_line_raw[i - 1] + center_line_raw[i] + center_line_raw[i] + center_line_raw[i + 1]) >> 2;
        }
        center_line[IMAGE_H - 1] = center_line_raw[IMAGE_H - 1];

          image_valid = 1;
      }

    image_update_track_status();
  }

void image_process(void)
{
    image_process_from(mt9v03x_image[0]);
}

int16 image_get_error(uint8 row)
{
    if(row >= IMAGE_H)
    {
        row = IMAGE_H - 1;
    }

    if(!image_valid)
    {
        return 0;
    }

    if(!image_row_width_valid(row))
    {
        return 0;
    }

    return (int16)center_line[row] - (IMAGE_W / 2);
}

int16 image_get_error_average(uint8 start_row, uint8 end_row)
{
    uint8 row;
    uint8 count;
    int16 error_sum;

    if((roundabout_state == ROUNDABOUT_LEFT_ENTER)
    && ((roundabout_left_enter_force_ticks > 0)
     || (roundabout_exit_force_ticks > 0)))
    {
        return ROUNDABOUT_LEFT_ENTER_FORCE_ERROR;
    }

    if(!image_valid)
    {
        return 0;
    }

    if(start_row < IMAGE_VALID_ROW_TOP)
    {
        start_row = IMAGE_VALID_ROW_TOP;
    }

    if(end_row > IMAGE_VALID_ROW_BOTTOM)
    {
        end_row = IMAGE_VALID_ROW_BOTTOM;
    }

    if(start_row > end_row)
    {
        return 0;
    }

    count = 0;
    error_sum = 0;
    for(row = start_row; row <= end_row; row += 5)
    {
        if(image_row_width_valid(row))
        {
            error_sum += (int16)center_line[row] - (IMAGE_W / 2);
            count++;
        }
    }

    if(count == 0)
    {
        return 0;
    }

    return error_sum / count;
}

uint8 image_get_confidence(void)
{
    return track_confidence;
}

uint8 image_get_track_state(void)
{
    return track_state;
}
