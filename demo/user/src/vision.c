#include "vision.h"
#include <math.h>
#include <string.h>

typedef struct
{
    int16 point;
    uint8 type;
} JumpPoint;

AT_DTCM_SECTION_ALIGN(uint8 vision_bin[IMG_H][IMG_W], 32);
AT_DTCM_SECTION_ALIGN(uint8 vision_vis[IMG_H][IMG_W], 32);
float         vision_left_pts[VISION_MAX_PTS][2];
float         vision_right_pts[VISION_MAX_PTS][2];
int16         vision_left_num      = 0;
int16         vision_right_num     = 0;
float         vision_left_ipm[VISION_MAX_PTS][2];
float         vision_right_ipm[VISION_MAX_PTS][2];
int16         vision_left_ipm_num  = 0;
int16         vision_right_ipm_num = 0;
VisionRowInfo vision_rows[IMG_H];
VisionStatus  vision_status;

/* 逆透视单应矩阵：原图 (x, y) -> 俯视图 (X, Y)，45cm 十字标定，1 像素 = 1 cm，中心 (94, 80) */
static const float s_ipm_rot[3][3] = {
    {  5.883634f,  14.132596f, -432.072775f },
    {  0.461853f,  22.482444f, -571.952814f },
    {  0.001666f,   0.151409f,    1.000000f }
};

uint8 Vision_PointToIPM(float src_x, float src_y, float *dst_x, float *dst_y)
{
    float w = s_ipm_rot[2][0] * src_x + s_ipm_rot[2][1] * src_y + s_ipm_rot[2][2];
    float x, y;
    if (fabsf(w) < 1.0e-4f)
    {
        return 0U;
    }
    x = (s_ipm_rot[0][0] * src_x + s_ipm_rot[0][1] * src_y + s_ipm_rot[0][2]) / w;
    y = (s_ipm_rot[1][0] * src_x + s_ipm_rot[1][1] * src_y + s_ipm_rot[1][2]) / w;
    if (x < 0.0f || x >= (float)IMG_W || y < 0.0f || y >= (float)IMG_H)
    {
        return 0U;
    }
    *dst_x = x;
    *dst_y = y;
    return 1U;
}

/* 仅对左右迷宫爬出的边线点集做逆透视映射（不整图映射，省算力） */
static void Vision_TransformEdgesIPM(void)
{
    int16 i;
    float ox, oy;

    vision_left_ipm_num = 0;
    for (i = 0; i < vision_left_num; i++)
    {
        if (Vision_PointToIPM(vision_left_pts[i][0], vision_left_pts[i][1], &ox, &oy))
        {
            vision_left_ipm[vision_left_ipm_num][0] = ox;
            vision_left_ipm[vision_left_ipm_num][1] = oy;
            vision_left_ipm_num++;
        }
    }

    vision_right_ipm_num = 0;
    for (i = 0; i < vision_right_num; i++)
    {
        if (Vision_PointToIPM(vision_right_pts[i][0], vision_right_pts[i][1], &ox, &oy))
        {
            vision_right_ipm[vision_right_ipm_num][0] = ox;
            vision_right_ipm[vision_right_ipm_num][1] = oy;
            vision_right_ipm_num++;
        }
    }
}

static inline int16 ClampCol(int16 x)
{
    if (x < 1) return 1;
    if (x > (int16)(IMG_W - 2)) return (int16)(IMG_W - 2);
    return x;
}

/* 裁剪顶部无效行后的优化大津法（纯单精度 float，无 double / pow） */
static uint8 Vision_CalcOtsu(const uint8 img[IMG_H][IMG_W], int16 start_row)
{
    uint32 hist[256];
    float  prob[256];
    uint32 pixel_sum = 0U;
    uint32 gray_sum  = 0U;
    int16  r, c;
    uint16 g;

    memset(hist, 0, sizeof(hist));

    if (start_row < 0) start_row = 0;
    if (start_row >= IMG_H) start_row = 0;

    for (r = start_row; r < IMG_H; r++)
    {
        for (c = 0; c < IMG_W; c++)
        {
            uint8 v = img[r][c];
            hist[v]++;
            gray_sum += (uint32)v;
            pixel_sum++;
        }
    }

    if (pixel_sum == 0U)
    {
        return (uint8)VISION_THRE_STATIC_MIN;
    }

    float inv_sum = 1.0f / (float)pixel_sum;
    float mean_all = (float)gray_sum * inv_sum;

    for (g = 0U; g < 256U; g++)
    {
        prob[g] = (float)hist[g] * inv_sum;
    }

    float w0 = 0.0f;
    float u0_tmp = 0.0f;
    float best_var = -1.0f;
    uint8 best_th = (uint8)VISION_THRE_STATIC_MIN;

    for (g = 0U; g < VISION_THRE_DETACH_MAX; g++)
    {
        w0 += prob[g];
        u0_tmp += (float)g * prob[g];

        if (w0 <= 1e-6f || w0 >= (1.0f - 1e-6f))
        {
            continue;
        }

        float w1 = 1.0f - w0;
        float u0 = u0_tmp / w0;
        float u1 = (mean_all - u0_tmp) / w1;
        float diff = u0 - u1;
        float var = w0 * w1 * diff * diff;

        if (var > best_var)
        {
            best_var = var;
            best_th = (uint8)g;
        }
    }

    if (best_th < (uint8)VISION_THRE_STATIC_MIN)
    {
        best_th = (uint8)VISION_THRE_STATIC_MIN;
    }
    return best_th;
}

/* 二值化 + 简单孤立黑点滤波（参考 my_zf Get01change_dajin + Pixle_Filter） */
static void Vision_Binarize(const uint8 img[IMG_H][IMG_W])
{
    int16 r, c;
    uint8 th = Vision_CalcOtsu(img, vision_status.offline);
    vision_status.threshold = th;

    for (r = 0; r < IMG_H; r++)
    {
        for (c = 0; c < IMG_W; c++)
        {
            /* 两侧暗角轻微补偿 */
            int16 local_th = (int16)th;
            if (c <= 20 || c >= (IMG_W - 21))
            {
                local_th -= 8;
                if (local_th < 1) local_th = 1;
            }
            vision_bin[r][c] = (img[r][c] > (uint8)local_th) ? 1U : 0U;
        }
    }

    /* 去除赛道内部的单点孤立黑噪点 */
    for (r = vision_status.offline; r < IMG_H - 1; r++)
    {
        for (c = 1; c < IMG_W - 1; c++)
        {
            if (vision_bin[r][c] == 0U)
            {
                uint8 neighbors = (uint8)(vision_bin[r - 1][c] + vision_bin[r + 1][c] +
                                          vision_bin[r][c - 1] + vision_bin[r][c + 1]);
                if (neighbors >= 3U)
                {
                    vision_bin[r][c] = 1U;
                }
            }
        }
    }
}

/* 寻找最长白列，并从底行出发找到左右八邻域起扫点（参考 CYH-NYY19 2最长白列.txt） */
static void Vision_FindLongestWhiteAndSeeds(void)
{
    int16 best_col = (int16)(IMG_W / 2);
    int16 best_top = (int16)(IMG_H - 1);
    int16 start_row = (int16)(IMG_H - 3);   /* 第 117 行起扫，避开最底 2 行边缘畸变 */
    int16 c, r, x;

    for (c = 10; c <= (int16)(IMG_W - 11); c += 2)
    {
        if (vision_bin[start_row][c] == 0U)
        {
            continue;
        }

        int16 top_row = 5;
        for (r = start_row; r >= 5; r--)
        {
            if (vision_bin[r][c] == 1U &&
                vision_bin[r - 1][c] == 0U &&
                vision_bin[r - 2][c] == 0U)
            {
                top_row = r;
                break;
            }
        }

        /* 优先选冲得最高（行号最小）的列；一样高时选更靠近画面中心的列 */
        if (top_row < best_top)
        {
            best_top = top_row;
            best_col = c;
        }
        else if (top_row == best_top)
        {
            int16 d_new = (c > (IMG_W / 2)) ? (int16)(c - (IMG_W / 2)) : (int16)((IMG_W / 2) - c);
            int16 d_old = (best_col > (IMG_W / 2)) ? (int16)(best_col - (IMG_W / 2)) : (int16)((IMG_W / 2) - best_col);
            if (d_new < d_old)
            {
                best_col = c;
            }
        }
    }

    vision_status.longest_col       = best_col;
    vision_status.longest_top_row   = best_top;
    vision_status.start_left_found  = 0U;
    vision_status.start_right_found = 0U;
    vision_status.start_left_x      = 1;
    vision_status.start_left_y      = start_row;
    vision_status.start_right_x     = (int16)(IMG_W - 2);
    vision_status.start_right_y     = start_row;

    /* 从最长白列底端向左找左边线起点（白->黑跳变） */
    for (x = best_col; x >= 2; x--)
    {
        if (vision_bin[start_row][x] == 1U && vision_bin[start_row][x - 1] == 0U)
        {
            vision_status.start_left_x     = x;
            vision_status.start_left_y     = start_row;
            vision_status.start_left_found = 1U;
            break;
        }
    }

    /* 从最长白列底端向右找右边线起点（白->黑跳变） */
    for (x = best_col; x <= (int16)(IMG_W - 3); x++)
    {
        if (vision_bin[start_row][x] == 1U && vision_bin[start_row][x + 1] == 0U)
        {
            vision_status.start_right_x     = x;
            vision_status.start_right_y     = start_row;
            vision_status.start_right_found = 1U;
            break;
        }
    }
}

/* 4 方向左右手迷宫爬线（方向：0=上, 1=左, 2=下, 3=右） */
static const int8 s_dir_front[4][2]      = {{0, -1}, {-1, 0}, {0, 1}, {1, 0}};
static const int8 s_dir_frontleft[4][2]  = {{-1, -1}, {-1, 1}, {1, 1}, {1, -1}};
static const int8 s_dir_frontright[4][2] = {{1, -1}, {-1, -1}, {-1, 1}, {1, 1}};

static uint8 Vision_IsWhite(int16 x, int16 y)
{
    if (x < 0 || x >= IMG_W || y < 0 || y >= IMG_H)
    {
        return 0U;
    }
    return vision_bin[y][x];
}

static void Vision_MazeTraceLeft(void)
{
    int16 x, y;
    uint8 dir = 0U;
    uint8 turn = 0U;
    int16 step = 0;
    vision_left_num = 0;

    if (!vision_status.start_left_found)
    {
        return;
    }

    x = vision_status.start_left_x;
    y = vision_status.start_left_y;
    vision_left_pts[0][0] = (float)x;
    vision_left_pts[0][1] = (float)y;
    vision_left_num = 1;

    while (vision_left_num < VISION_MAX_PTS && turn < 4U && step < 260)
    {
        int16 fx  = (int16)(x + s_dir_front[dir][0]);
        int16 fy  = (int16)(y + s_dir_front[dir][1]);
        int16 flx = (int16)(x + s_dir_frontleft[dir][0]);
        int16 fly = (int16)(y + s_dir_frontleft[dir][1]);

        if (!Vision_IsWhite(fx, fy))
        {
            dir = (uint8)((dir + 3U) & 3U); /* 正前撞黑墙 -> 右转 */
            turn++;
        }
        else if (!Vision_IsWhite(flx, fly))
        {
            x = fx;
            y = fy;
            vision_left_pts[vision_left_num][0] = (float)x;
            vision_left_pts[vision_left_num][1] = (float)y;
            vision_left_num++;
            turn = 0U;
        }
        else
        {
            x = flx;
            y = fly;
            dir = (uint8)((dir + 1U) & 3U); /* 左前变白 -> 迈向拐角并左转 */
            vision_left_pts[vision_left_num][0] = (float)x;
            vision_left_pts[vision_left_num][1] = (float)y;
            vision_left_num++;
            turn = 0U;
        }

        step++;
        if (x <= 1 || x >= (IMG_W - 2) || y <= 5 || y >= (IMG_H - 1))
        {
            break;
        }
    }
}

static void Vision_MazeTraceRight(void)
{
    int16 x, y;
    uint8 dir = 0U;
    uint8 turn = 0U;
    int16 step = 0;
    vision_right_num = 0;

    if (!vision_status.start_right_found)
    {
        return;
    }

    x = vision_status.start_right_x;
    y = vision_status.start_right_y;
    vision_right_pts[0][0] = (float)x;
    vision_right_pts[0][1] = (float)y;
    vision_right_num = 1;

    while (vision_right_num < VISION_MAX_PTS && turn < 4U && step < 260)
    {
        int16 fx  = (int16)(x + s_dir_front[dir][0]);
        int16 fy  = (int16)(y + s_dir_front[dir][1]);
        int16 frx = (int16)(x + s_dir_frontright[dir][0]);
        int16 fry = (int16)(y + s_dir_frontright[dir][1]);

        if (!Vision_IsWhite(fx, fy))
        {
            dir = (uint8)((dir + 1U) & 3U); /* 正前撞黑墙 -> 左转 */
            turn++;
        }
        else if (!Vision_IsWhite(frx, fry))
        {
            x = fx;
            y = fy;
            vision_right_pts[vision_right_num][0] = (float)x;
            vision_right_pts[vision_right_num][1] = (float)y;
            vision_right_num++;
            turn = 0U;
        }
        else
        {
            x = frx;
            y = fry;
            dir = (uint8)((dir + 3U) & 3U); /* 右前变白 -> 迈向拐角并右转 */
            vision_right_pts[vision_right_num][0] = (float)x;
            vision_right_pts[vision_right_num][1] = (float)y;
            vision_right_num++;
            turn = 0U;
        }

        step++;
        if (x <= 1 || x >= (IMG_W - 2) || y <= 5 || y >= (IMG_H - 1))
        {
            break;
        }
    }
}

/* 将左右手迷宫点集投影到逐行数组（便于屏幕/中线可视化对比；未覆盖行标为丢边） */
static void Vision_ProjectMazeToRows(void)
{
    int16 r, i;
    int16 top_row = vision_status.longest_top_row;
    if (top_row < VISION_OFFLINE_DEFAULT) top_row = VISION_OFFLINE_DEFAULT;
    vision_status.offline        = top_row;
    vision_status.left_lost_cnt  = 0;
    vision_status.right_lost_cnt = 0;
    vision_status.both_lost_cnt  = 0;

    for (r = 0; r < IMG_H; r++)
    {
        vision_rows[r].left_border   = 1;
        vision_rows[r].right_border  = (int16)(IMG_W - 2);
        vision_rows[r].is_left_find  = 'W';
        vision_rows[r].is_right_find = 'W';
    }

    for (i = 0; i < vision_left_num; i++)
    {
        int16 px = ClampCol((int16)vision_left_pts[i][0]);
        int16 py = (int16)vision_left_pts[i][1];
        if (py >= 0 && py < IMG_H)
        {
            if (vision_rows[py].is_left_find == 'W' || px > vision_rows[py].left_border)
            {
                vision_rows[py].left_border  = px;
                vision_rows[py].is_left_find = 'T';
            }
        }
    }

    for (i = 0; i < vision_right_num; i++)
    {
        int16 px = ClampCol((int16)vision_right_pts[i][0]);
        int16 py = (int16)vision_right_pts[i][1];
        if (py >= 0 && py < IMG_H)
        {
            if (vision_rows[py].is_right_find == 'W' || px < vision_rows[py].right_border)
            {
                vision_rows[py].right_border  = px;
                vision_rows[py].is_right_find = 'T';
            }
        }
    }

    for (r = top_row; r < IMG_H; r++)
    {
        if (vision_rows[r].left_border > vision_rows[r].right_border)
        {
            int16 mid = (int16)((vision_rows[r].left_border + vision_rows[r].right_border) / 2);
            vision_rows[r].left_border  = mid;
            vision_rows[r].right_border = mid;
        }
        vision_rows[r].center = (int16)((vision_rows[r].left_border + vision_rows[r].right_border) / 2);
        vision_rows[r].wide   = (int16)(vision_rows[r].right_border - vision_rows[r].left_border);

        if (vision_rows[r].is_left_find  == 'W') vision_status.left_lost_cnt++;
        if (vision_rows[r].is_right_find == 'W') vision_status.right_lost_cnt++;
        if (vision_rows[r].is_left_find  == 'W' && vision_rows[r].is_right_find == 'W')
        {
            vision_status.both_lost_cnt++;
        }
    }
}

/* 在区间 [low, high] 内寻找边线跳变点（参考 my_zf GetJumpPointFromDet） */
static void Vision_FindJumpPoint(const uint8 *row_ptr, uint8 side, int16 low, int16 high, JumpPoint *out)
{
    int16 x;
    out->point = (int16)((low + high) / 2);
    out->type  = 'W';

    if (side == 'L')
    {
        for (x = high; x >= low; x--)
        {
            if (row_ptr[x] == 1U && row_ptr[x - 1] == 0U)
            {
                out->point = x;
                out->type  = 'T';
                return;
            }
        }
        if (row_ptr[(low + high) / 2] != 0U)
        {
            out->point = (int16)((low + high) / 2);
            out->type  = 'W';
        }
        else
        {
            out->point = high;
            out->type  = 'H';
        }
    }
    else
    {
        for (x = low; x <= high; x++)
        {
            if (row_ptr[x] == 1U && row_ptr[x + 1] == 0U)
            {
                out->point = x;
                out->type  = 'T';
                return;
            }
        }
        if (row_ptr[(low + high) / 2] != 0U)
        {
            out->point = (int16)((low + high) / 2);
            out->type  = 'W';
        }
        else
        {
            out->point = low;
            out->type  = 'H';
        }
    }
}

/* 确定底边 5 行初始左右边线（参考 my_zf DrawLinesFirst） */
static void Vision_ScanBottomRows(void)
{
    int16 mid_col = (int16)(IMG_W / 2);
    int16 r = (int16)(IMG_H - 1);
    const uint8 *p = vision_bin[r];
    int16 left_b = 1;
    int16 right_b = (int16)(IMG_W - 2);
    int16 x;

    if (p[mid_col] == 0U)
    {
        /* 底边中点为黑时向两边寻找最近白赛道 */
        int16 offset;
        for (offset = 1; offset < mid_col - 1; offset++)
        {
            if (p[mid_col - offset] != 0U || p[mid_col + offset] != 0U)
            {
                break;
            }
        }

        if (p[mid_col - offset] != 0U)
        {
            right_b = (int16)(mid_col - offset);
            left_b  = 1;
            for (x = right_b; x > 1; x--)
            {
                if (p[x] == 0U && p[x - 1] == 0U)
                {
                    left_b = x;
                    break;
                }
            }
        }
        else if (p[mid_col + offset] != 0U)
        {
            left_b  = (int16)(mid_col + offset);
            right_b = (int16)(IMG_W - 2);
            for (x = left_b; x < IMG_W - 2; x++)
            {
                if (p[x] == 0U && p[x + 1] == 0U)
                {
                    right_b = x;
                    break;
                }
            }
        }
    }
    else
    {
        /* 正常情况：从中心向左右分别扫到连续两个黑点 */
        left_b = 1;
        for (x = mid_col; x > 1; x--)
        {
            if (p[x] == 0U && p[x - 1] == 0U)
            {
                left_b = (int16)(x + 1);
                break;
            }
        }

        right_b = (int16)(IMG_W - 2);
        for (x = mid_col; x < IMG_W - 2; x++)
        {
            if (p[x] == 0U && p[x + 1] == 0U)
            {
                right_b = (int16)(x - 1);
                break;
            }
        }
    }

    vision_rows[r].left_border   = ClampCol(left_b);
    vision_rows[r].right_border  = ClampCol(right_b);
    vision_rows[r].center        = (int16)((vision_rows[r].left_border + vision_rows[r].right_border) / 2);
    vision_rows[r].wide          = (int16)(vision_rows[r].right_border - vision_rows[r].left_border);
    vision_rows[r].is_left_find  = (left_b <= 2) ? 'W' : 'T';
    vision_rows[r].is_right_find = (right_b >= IMG_W - 3) ? 'W' : 'T';

    /* 向上连续扫描底边其余 4 行 */
    for (r = (int16)(IMG_H - 2); r >= (int16)(IMG_H - 5); r--)
    {
        int16 seed = vision_rows[r + 1].center;
        p = vision_bin[r];

        left_b = 1;
        for (x = seed; x > 1; x--)
        {
            if (p[x] == 0U && p[x - 1] == 0U)
            {
                left_b = (int16)(x + 1);
                break;
            }
        }

        right_b = (int16)(IMG_W - 2);
        for (x = seed; x < IMG_W - 2; x++)
        {
            if (p[x] == 0U && p[x + 1] == 0U)
            {
                right_b = (int16)(x - 1);
                break;
            }
        }

        vision_rows[r].left_border   = ClampCol(left_b);
        vision_rows[r].right_border  = ClampCol(right_b);
        vision_rows[r].center        = (int16)((vision_rows[r].left_border + vision_rows[r].right_border) / 2);
        vision_rows[r].wide          = (int16)(vision_rows[r].right_border - vision_rows[r].left_border);
        vision_rows[r].is_left_find  = (left_b <= 2) ? 'W' : 'T';
        vision_rows[r].is_right_find = (right_b >= IMG_W - 3) ? 'W' : 'T';
    }
}

/* 自底向上逐行追逐左右边线并计算中线（参考 my_zf DrawLinesProcess） */
static void Vision_ScanLinesUpward(void)
{
    int16 r, x;
    vision_status.left_lost_cnt  = 0;
    vision_status.right_lost_cnt = 0;
    vision_status.both_lost_cnt  = 0;

    for (r = (int16)(IMG_H - 6); r >= vision_status.offline; r--)
    {
        const uint8 *p = vision_bin[r];
        JumpPoint jp_l, jp_r;
        int16 lo, hi;

        /* 扫左边线 */
        lo = ClampCol((int16)(vision_rows[r + 1].left_border - VISION_SCAN_INTERVAL));
        hi = ClampCol((int16)(vision_rows[r + 1].left_border + VISION_SCAN_INTERVAL));
        Vision_FindJumpPoint(p, 'L', lo, hi, &jp_l);

        /* 扫右边线 */
        lo = ClampCol((int16)(vision_rows[r + 1].right_border - VISION_SCAN_INTERVAL));
        hi = ClampCol((int16)(vision_rows[r + 1].right_border + VISION_SCAN_INTERVAL));
        Vision_FindJumpPoint(p, 'R', lo, hi, &jp_r);

        vision_rows[r].left_border   = (jp_l.type == 'W') ? vision_rows[r + 1].left_border  : jp_l.point;
        vision_rows[r].right_border  = (jp_r.type == 'W') ? vision_rows[r + 1].right_border : jp_r.point;
        vision_rows[r].is_left_find  = jp_l.type;
        vision_rows[r].is_right_find = jp_r.type;

        /* 大跳变 H 类边线在两边界之间重搜 */
        if (vision_rows[r].is_left_find == 'H')
        {
            for (x = (int16)(vision_rows[r].left_border + 1); x <= (int16)(vision_rows[r].right_border - 1); x++)
            {
                if (p[x] == 0U && p[x + 1] != 0U)
                {
                    vision_rows[r].left_border  = (int16)(x + 1);
                    vision_rows[r].is_left_find = 'T';
                    break;
                }
                else if (p[x] != 0U)
                {
                    break;
                }
            }
        }

        if (vision_rows[r].is_right_find == 'H')
        {
            for (x = (int16)(vision_rows[r].right_border - 1); x >= (int16)(vision_rows[r].left_border + 1); x--)
            {
                if (p[x] == 0U && p[x - 1] != 0U)
                {
                    vision_rows[r].right_border  = (int16)(x - 1);
                    vision_rows[r].is_right_find = 'T';
                    break;
                }
                else if (p[x] != 0U)
                {
                    break;
                }
            }
        }

        if (vision_rows[r].left_border > vision_rows[r].right_border)
        {
            int16 mid = (int16)((vision_rows[r].left_border + vision_rows[r].right_border) / 2);
            vision_rows[r].left_border  = mid;
            vision_rows[r].right_border = mid;
        }

        vision_rows[r].center = (int16)((vision_rows[r].left_border + vision_rows[r].right_border) / 2);
        vision_rows[r].wide   = (int16)(vision_rows[r].right_border - vision_rows[r].left_border);

        if (vision_rows[r].is_left_find  == 'W') vision_status.left_lost_cnt++;
        if (vision_rows[r].is_right_find == 'W') vision_status.right_lost_cnt++;
        if (vision_rows[r].is_left_find  == 'W' && vision_rows[r].is_right_find == 'W')
        {
            vision_status.both_lost_cnt++;
        }
    }
}

/* 5 点三角滤波（权重 1:2:3:2:1 / 9.0f），平滑左右边线与中线，消除 1 像素锯齿并保留弯道拐点 */
static void Vision_TriangularFilter(void)
{
    int16 start = (int16)(vision_status.offline + 2);
    int16 end   = (int16)(IMG_H - 3);
    int16 r;
    int16 tmp_l[IMG_H];
    int16 tmp_r[IMG_H];

    if (start > end) return;

    for (r = start; r <= end; r++)
    {
        float fl = (1.0f * (float)vision_rows[r - 2].left_border +
                    2.0f * (float)vision_rows[r - 1].left_border +
                    3.0f * (float)vision_rows[r].left_border +
                    2.0f * (float)vision_rows[r + 1].left_border +
                    1.0f * (float)vision_rows[r + 2].left_border) / 9.0f;

        float fr = (1.0f * (float)vision_rows[r - 2].right_border +
                    2.0f * (float)vision_rows[r - 1].right_border +
                    3.0f * (float)vision_rows[r].right_border +
                    2.0f * (float)vision_rows[r + 1].right_border +
                    1.0f * (float)vision_rows[r + 2].right_border) / 9.0f;

        tmp_l[r] = ClampCol((int16)(fl + 0.5f));
        tmp_r[r] = ClampCol((int16)(fr + 0.5f));
    }

    for (r = start; r <= end; r++)
    {
        vision_rows[r].left_border  = tmp_l[r];
        vision_rows[r].right_border = tmp_r[r];
        if (vision_rows[r].left_border > vision_rows[r].right_border)
        {
            int16 mid = (int16)((vision_rows[r].left_border + vision_rows[r].right_border) / 2);
            vision_rows[r].left_border  = mid;
            vision_rows[r].right_border = mid;
        }
        vision_rows[r].center = (int16)((vision_rows[r].left_border + vision_rows[r].right_border) / 2);
        vision_rows[r].wide   = (int16)(vision_rows[r].right_border - vision_rows[r].left_border);
    }
}

/* 计算前瞻中线偏差（默认取中场 55~85 行均值，右偏为正） */
static void Vision_CalcMidError(void)
{
    int16 r;
    float sum = 0.0f;
    float cnt = 0.0f;
    float img_mid = (float)(IMG_W / 2);

    for (r = 55; r <= 85; r++)
    {
        if (r < vision_status.offline || r >= IMG_H) continue;
        sum += ((float)vision_rows[r].center - img_mid);
        cnt += 1.0f;
    }

    vision_status.mid_error = (cnt > 0.0f) ? (sum / cnt) : 0.0f;
}

/* 生成可视化叠加图：支持二值化底图、原灰度底图或边界逆透视俯视图 */
static void Vision_RenderOverlay(const uint8 src_gray[IMG_H][IMG_W])
{
    int16 r, c;
    if (vision_status.vis_mode == VISION_VIS_IPM)
    {
        int16 i;
        memset(vision_vis, 20U, sizeof(vision_vis));

        /* 画 45px 赛道标准宽竖向参考线（x = 94 +- 22）及中轴虚线 */
        for (r = 0; r < IMG_H; r += 2)
        {
            vision_vis[r][72] = 70U;
            vision_vis[r][116] = 70U;
            if ((r & 3) == 0) vision_vis[r][94] = 55U;
        }

        /* 叠画逆透视后的左右边线点集（左=255纯白，右=175浅灰） */
        for (i = 0; i < vision_left_ipm_num; i++)
        {
            int16 px = (int16)(vision_left_ipm[i][0] + 0.5f);
            int16 py = (int16)(vision_left_ipm[i][1] + 0.5f);
            if (px >= 1 && px < (IMG_W - 1) && py >= 0 && py < IMG_H)
            {
                vision_vis[py][px]     = 255U;
                vision_vis[py][px - 1] = 255U;
            }
        }
        for (i = 0; i < vision_right_ipm_num; i++)
        {
            int16 px = (int16)(vision_right_ipm[i][0] + 0.5f);
            int16 py = (int16)(vision_right_ipm[i][1] + 0.5f);
            if (px >= 1 && px < (IMG_W - 1) && py >= 0 && py < IMG_H)
            {
                vision_vis[py][px]     = 175U;
                vision_vis[py][px + 1] = 175U;
            }
        }
        return;
    }

    if (vision_status.vis_mode == VISION_VIS_GRAY)
    {
        memcpy(vision_vis, src_gray, sizeof(vision_vis));
    }
    else
    {
        for (r = 0; r < IMG_H; r++)
        {
            for (c = 0; c < IMG_W; c++)
            {
                vision_vis[r][c] = vision_bin[r][c] ? 235U : 25U;
            }
        }
    }

    for (r = vision_status.offline; r < IMG_H; r++)
    {
        int16 mc = ClampCol(vision_rows[r].center);
        vision_vis[r][mc] = 0U;     /* 中线：纯黑加粗 */
        if (mc > 1) vision_vis[r][mc - 1] = 0U;
    }

    /* 直接叠画 4 方向左右手迷宫爬出的原始点集 */
    {
        int16 i;
        for (i = 0; i < vision_left_num; i++)
        {
            int16 px = ClampCol((int16)vision_left_pts[i][0]);
            int16 py = (int16)vision_left_pts[i][1];
            if (py >= 0 && py < IMG_H) vision_vis[py][px] = 170U;
        }
        for (i = 0; i < vision_right_num; i++)
        {
            int16 px = ClampCol((int16)vision_right_pts[i][0]);
            int16 py = (int16)vision_right_pts[i][1];
            if (py >= 0 && py < IMG_H) vision_vis[py][px] = 90U;
        }
    }

    /* 叠加显示最长白列（细虚线）与左右起扫点（3x3 标记块），便于在 VOFA+ 直接检验 */
    {
        int16 lc = ClampCol(vision_status.longest_col);
        int16 lt = vision_status.longest_top_row;
        if (lt < 0) lt = 0;
        for (r = lt; r < IMG_H; r += 2)
        {
            vision_vis[r][lc] = 120U;
        }

        if (vision_status.start_left_found)
        {
            int16 sx = ClampCol(vision_status.start_left_x);
            int16 sy = vision_status.start_left_y;
            if (sy >= 1 && sy < IMG_H - 1)
            {
                vision_vis[sy][sx] = 0U;
                vision_vis[sy - 1][sx] = 0U;
                vision_vis[sy + 1][sx] = 0U;
                vision_vis[sy][sx - 1] = 0U;
                vision_vis[sy][sx + 1] = 0U;
            }
        }
        if (vision_status.start_right_found)
        {
            int16 sx = ClampCol(vision_status.start_right_x);
            int16 sy = vision_status.start_right_y;
            if (sy >= 1 && sy < IMG_H - 1)
            {
                vision_vis[sy][sx] = 0U;
                vision_vis[sy - 1][sx] = 0U;
                vision_vis[sy + 1][sx] = 0U;
                vision_vis[sy][sx - 1] = 0U;
                vision_vis[sy][sx + 1] = 0U;
            }
        }
    }
}

void Vision_Init(void)
{
    memset(vision_bin, 0, sizeof(vision_bin));
    memset(vision_vis, 0, sizeof(vision_vis));
    memset(vision_left_pts, 0, sizeof(vision_left_pts));
    memset(vision_right_pts, 0, sizeof(vision_right_pts));
    memset(vision_left_ipm, 0, sizeof(vision_left_ipm));
    memset(vision_right_ipm, 0, sizeof(vision_right_ipm));
    memset(vision_rows, 0, sizeof(vision_rows));
    memset(&vision_status, 0, sizeof(vision_status));
    vision_left_num        = 0;
    vision_right_num       = 0;
    vision_left_ipm_num    = 0;
    vision_right_ipm_num   = 0;
    vision_status.offline  = VISION_OFFLINE_DEFAULT;
    vision_status.vis_mode = VISION_VIS_BINARY;
}

void Vision_SetVisMode(uint8 mode)
{
    if (mode == VISION_VIS_IPM)
    {
        vision_status.vis_mode = VISION_VIS_IPM;
    }
    else if (mode == VISION_VIS_GRAY)
    {
        vision_status.vis_mode = VISION_VIS_GRAY;
    }
    else
    {
        vision_status.vis_mode = VISION_VIS_BINARY;
    }
}

void Vision_Process(const uint8 src_gray[IMG_H][IMG_W])
{
    Vision_Binarize(src_gray);
    Vision_FindLongestWhiteAndSeeds();
    Vision_MazeTraceLeft();
    Vision_MazeTraceRight();
    Vision_TransformEdgesIPM();
    Vision_ProjectMazeToRows();
    Vision_TriangularFilter();
    Vision_CalcMidError();
    Vision_RenderOverlay(src_gray);
}
