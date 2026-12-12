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
float         vision_left_res[VISION_IPM_MAX_PTS][2];
float         vision_right_res[VISION_IPM_MAX_PTS][2];
int16         vision_left_res_num  = 0;
int16         vision_right_res_num = 0;
float         vision_mid_left[VISION_IPM_MAX_PTS][2];
float         vision_mid_right[VISION_IPM_MAX_PTS][2];
int16         vision_mid_left_num  = 0;
int16         vision_mid_right_num = 0;
float         vision_mid_ipm[VISION_IPM_MAX_PTS][2];
int16         vision_mid_ipm_num   = 0;
static float  s_left_blur[VISION_MAX_PTS][2];
static float  s_right_blur[VISION_MAX_PTS][2];
static float  s_left_ang[VISION_IPM_MAX_PTS];
static float  s_left_nms[VISION_IPM_MAX_PTS];
static float  s_right_ang[VISION_IPM_MAX_PTS];
static float  s_right_nms[VISION_IPM_MAX_PTS];
VisionRowInfo vision_rows[IMG_H];
VisionStatus  vision_status;

/* 逆透视单应矩阵：原图 (x, y) -> 俯视图 (X, Y)，45x45cm 十字重新标定，1 像素 = 1 cm，中心 (94, 80) */
static const float s_ipm_rot[3][3] = {
    {   3.533906f,   8.833558f, -232.884467f },
    {   0.086387f,  14.004661f, -293.873078f },
    {   0.000067f,   0.094478f,    1.000000f }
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

static inline int16 ClampIndex(int16 idx, int16 lo, int16 hi)
{
    if (idx < lo) return lo;
    if (idx > hi) return hi;
    return idx;
}

/* 二维点集三角滤波（kernel 为奇数，纯单精度 float） */
static void Vision_BlurPoints(const float pts_in[][2], float pts_out[][2], int16 num, int16 kernel)
{
    int16 half = (int16)(kernel / 2);
    float inv_sum = 1.0f / (float)((half + 1) * (half + 1));
    int16 i, j;

    for (i = 0; i < num; i++)
    {
        float sx = 0.0f;
        float sy = 0.0f;
        for (j = (int16)(-half); j <= half; j++)
        {
            int16 idx = ClampIndex((int16)(i + j), 0, (int16)(num - 1));
            int16 abs_j = (j < 0) ? (int16)(-j) : j;
            float w = (float)(half + 1 - abs_j);
            sx += pts_in[idx][0] * w;
            sy += pts_in[idx][1] * w;
        }
        pts_out[i][0] = sx * inv_sum;
        pts_out[i][1] = sy * inv_sum;
    }
}

/* 二维点集等距重采样（点间距 dist 单位为像素=cm，纯单精度 float） */
static int16 Vision_ResamplePoints(const float pts_in[][2], int16 num_in,
                                   float pts_out[][2], int16 max_out, float dist)
{
    int16 len = 0;
    int16 i;

    if (num_in <= 0 || max_out <= 0)
    {
        return 0;
    }

    pts_out[0][0] = pts_in[0][0];
    pts_out[0][1] = pts_in[0][1];
    len = 1;

    for (i = 0; i < (int16)(num_in - 1) && len < max_out; i++)
    {
        float x0 = pts_in[i][0];
        float y0 = pts_in[i][1];
        float x1 = pts_in[i + 1][0];
        float y1 = pts_in[i + 1][1];

        while (len < max_out)
        {
            float x   = pts_out[len - 1][0];
            float y   = pts_out[len - 1][1];
            float dx0 = x0 - x;
            float dy0 = y0 - y;
            float dx1 = x1 - x;
            float dy1 = y1 - y;
            float d0  = sqrtf(dx0 * dx0 + dy0 * dy0);
            float d1  = sqrtf(dx1 * dx1 + dy1 * dy1);
            float denom = d1 - d0;
            float r0, r1;

            if (fabsf(denom) < 1.0e-5f)
            {
                break;
            }
            r0 = (d1 - dist) / denom;
            r1 = 1.0f - r0;
            if (r0 < 0.0f || r1 < 0.0f)
            {
                break;
            }

            x0 = x0 * r0 + x1 * r1;
            y0 = y0 * r0 + y1 * r1;
            pts_out[len][0] = x0;
            pts_out[len][1] = y0;
            len++;
        }
    }

    return len;
}

/* 单边法向平移半宽（22.5cm）生成逆透视中线：side_sign = +1.0f 为左边线向右移，-1.0f 为右边线向左移 */
static int16 Vision_TrackSideMid(const float line[][2], int16 num,
                                 float mid[][2], int16 max_out,
                                 int16 approx_num, float half_w, float side_sign)
{
    int16 mnum = 0;
    int16 i;

    if (num < 2)
    {
        return 0;
    }

    for (i = 0; i < num && mnum < max_out; i++)
    {
        int16 i_next = ClampIndex((int16)(i + approx_num), 0, (int16)(num - 1));
        int16 i_prev = ClampIndex((int16)(i - approx_num), 0, (int16)(num - 1));
        float dx = line[i_next][0] - line[i_prev][0];
        float dy = line[i_next][1] - line[i_prev][1];
        float dn = sqrtf(dx * dx + dy * dy);
        float mx, my;

        if (dn < 1.0e-4f)
        {
            continue;
        }
        dx /= dn;
        dy /= dn;

        /* 边线自下而上（dy < 0）：左边线向右平移为 (-dy, +dx)，右边线向左平移为 (+dy, -dx) */
        mx = line[i][0] - side_sign * dy * half_w;
        my = line[i][1] + side_sign * dx * half_w;

        if (mx < 0.0f || mx >= (float)IMG_W || my < 0.0f || my >= (float)IMG_H)
        {
            continue;
        }
        mid[mnum][0] = mx;
        mid[mnum][1] = my;
        mnum++;
    }

    return mnum;
}

/* 计算等距点集局部转角（弧度，纯单精度 float） */
static void Vision_LocalAnglePoints(const float pts_in[][2], int16 num, float angle_out[], int16 dist)
{
    int16 i;
    for (i = 0; i < num; i++)
    {
        int16 ip, in;
        float dx1, dy1, dn1, dx2, dy2, dn2;
        float c1, s1, c2, s2;

        if (i <= 0 || i >= (int16)(num - 1))
        {
            angle_out[i] = 0.0f;
            continue;
        }
        ip  = ClampIndex((int16)(i - dist), 0, (int16)(num - 1));
        in  = ClampIndex((int16)(i + dist), 0, (int16)(num - 1));
        dx1 = pts_in[i][0] - pts_in[ip][0];
        dy1 = pts_in[i][1] - pts_in[ip][1];
        dn1 = sqrtf(dx1 * dx1 + dy1 * dy1);
        dx2 = pts_in[in][0] - pts_in[i][0];
        dy2 = pts_in[in][1] - pts_in[i][1];
        dn2 = sqrtf(dx2 * dx2 + dy2 * dy2);

        if (dn1 < 1.0e-4f || dn2 < 1.0e-4f)
        {
            angle_out[i] = 0.0f;
            continue;
        }
        c1 = dx1 / dn1;
        s1 = dy1 / dn1;
        c2 = dx2 / dn2;
        s2 = dy2 / dn2;
        angle_out[i] = atan2f(c1 * s2 - c2 * s1, c2 * c1 + s2 * s1);
    }
}

/* 局部转角非极大值抑制（NMS） */
static void Vision_NmsAngle(const float angle_in[], int16 num, float angle_out[], int16 kernel)
{
    int16 half = (int16)(kernel / 2);
    int16 i, j;
    for (i = 0; i < num; i++)
    {
        float v = angle_in[i];
        float av = fabsf(v);
        angle_out[i] = v;
        for (j = (int16)(-half); j <= half; j++)
        {
            int16 idx = ClampIndex((int16)(i + j), 0, (int16)(num - 1));
            if (fabsf(angle_in[idx]) > av)
            {
                angle_out[i] = 0.0f;
                break;
            }
        }
    }
}

/* 寻找向外拐出的 L 形直角拐点（左边线向左拐 outward_sign=-1.0f，右边线向右拐 outward_sign=+1.0f） */
static int16 Vision_FindOutwardLCorner(const float pts[][2], int16 num,
                                       float ang_raw[], float ang_nms[],
                                       float outward_sign)
{
    int16 i;
    if (num < 6)
    {
        return -1;
    }

    Vision_LocalAnglePoints(pts, num, ang_raw, 3);
    Vision_NmsAngle(ang_raw, num, ang_nms, 7);

    for (i = 2; i < (int16)(num - 2); i++)
    {
        float a = ang_nms[i];
        float signed_a = a * outward_sign;
        if (signed_a > 1.00f && signed_a < 2.25f)
        {
            int16 im1 = ClampIndex((int16)(i - 3), 0, (int16)(num - 1));
            int16 ip1 = ClampIndex((int16)(i + 3), 0, (int16)(num - 1));
            float dx1 = pts[i][0] - pts[im1][0];
            float dy1 = pts[i][1] - pts[im1][1];
            float dn1 = sqrtf(dx1 * dx1 + dy1 * dy1);
            float dx2 = pts[ip1][0] - pts[i][0];
            float dy2 = pts[ip1][1] - pts[i][1];
            float dn2 = sqrtf(dx2 * dx2 + dy2 * dy2);
            float conf = fabsf(a) - 0.5f * (fabsf(ang_raw[im1]) + fabsf(ang_raw[ip1]));

            /* 方向约束：真实十字/环岛外拐点必须是“拐前向上(dy1<0)、拐后向外(dx2*sign>0)”，过滤红砖内凹角点 */
            if (conf > 0.55f &&
                dn1 > 1.0e-4f && dy1 < -0.5f * dn1 &&
                dn2 > 1.0e-4f && (dx2 * outward_sign) > 0.5f * dn2)
            {
                return i;
            }
        }
    }
    return -1;
}

/* 十字入弯前：沿截断后的直线段方向向前外推补线，防止中线拐进横向岔路 */
static void Vision_ExtrapolateMidStraight(void)
{
    float sx, sy, dx, dy, dn;
    int16 n = vision_mid_ipm_num;

    if (n <= 0)
    {
        return;
    }
    sx = vision_mid_ipm[n - 1][0];
    sy = vision_mid_ipm[n - 1][1];

    if (n >= 3)
    {
        int16 base = (n > 6) ? (int16)(n - 6) : 0;
        dx = sx - vision_mid_ipm[base][0];
        dy = sy - vision_mid_ipm[base][1];
        dn = sqrtf(dx * dx + dy * dy);
        if (dn > 1.0f && dy < -0.5f * dn)
        {
            dx /= dn;
            dy /= dn;
        }
        else
        {
            dx = 0.0f;
            dy = -1.0f;
        }
    }
    else
    {
        dx = 0.0f;
        dy = -1.0f;
    }

    while (vision_mid_ipm_num < VISION_IPM_MAX_PTS)
    {
        sx += dx * VISION_IPM_RESAMPLE_DIST;
        sy += dy * VISION_IPM_RESAMPLE_DIST;
        if (sx < 1.0f || sx >= (float)(IMG_W - 1) || sy < 15.0f || sy >= (float)(IMG_H - 1))
        {
            break;
        }
        vision_mid_ipm[vision_mid_ipm_num][0] = sx;
        vision_mid_ipm[vision_mid_ipm_num][1] = sy;
        vision_mid_ipm_num++;
    }
}

/* 十字中段/入十字：沿最长白列向上扫描远端出口赛道并映射到逆透视点集 */
static int16 Vision_ScanCrossFarMid(float far_pts[][2], int16 max_out)
{
    int16 r;
    int16 cnt = 0;
    int16 col = ClampIndex(vision_status.longest_col, 1, (int16)(IMG_W - 2));
    int16 top = vision_status.longest_top_row + 2;
    if (top < VISION_OFFLINE_DEFAULT) top = VISION_OFFLINE_DEFAULT;

    for (r = 68; r >= top && cnt < max_out; r -= 2)
    {
        int16 lx = -1, rx = -1, x;
        if (vision_bin[r][col] == 0U) continue;

        for (x = col; x >= 2; x--)
        {
            if (vision_bin[r][x] == 1U && vision_bin[r][x - 1] == 0U)
            {
                lx = x;
                break;
            }
        }
        for (x = col; x <= (int16)(IMG_W - 3); x++)
        {
            if (vision_bin[r][x] == 1U && vision_bin[r][x + 1] == 0U)
            {
                rx = x;
                break;
            }
        }

        if (lx > 0 && rx > lx && (rx - lx) >= 12 && (rx - lx) <= 130)
        {
            float ox, oy;
            float mx = 0.5f * (float)(lx + rx);
            if (Vision_PointToIPM(mx, (float)r, &ox, &oy))
            {
                far_pts[cnt][0] = ox;
                far_pts[cnt][1] = oy;
                cnt++;
            }
        }
    }
    return cnt;
}

/* 将入口截断中线与十字远端出口直线拉通补线；若远端不可见则退回直线外推 */
static void Vision_ConnectCrossToFar(void)
{
    static float s_far_pts[VISION_IPM_MAX_PTS][2];
    int16 far_num = Vision_ScanCrossFarMid(s_far_pts, VISION_IPM_MAX_PTS);
    int16 i;

    if (far_num <= 0)
    {
        Vision_ExtrapolateMidStraight();
        return;
    }

    if (vision_mid_ipm_num > 0)
    {
        float x0 = vision_mid_ipm[vision_mid_ipm_num - 1][0];
        float y0 = vision_mid_ipm[vision_mid_ipm_num - 1][1];
        float x1 = s_far_pts[0][0];
        float y1 = s_far_pts[0][1];
        float dx = x1 - x0;
        float dy = y1 - y0;
        float dist = sqrtf(dx * dx + dy * dy);
        int16 steps = (int16)(dist / VISION_IPM_RESAMPLE_DIST);

        if (steps > 1)
        {
            float inv_steps = 1.0f / (float)steps;
            for (i = 1; i < steps && vision_mid_ipm_num < VISION_IPM_MAX_PTS; i++)
            {
                float t = (float)i * inv_steps;
                vision_mid_ipm[vision_mid_ipm_num][0] = x0 + dx * t;
                vision_mid_ipm[vision_mid_ipm_num][1] = y0 + dy * t;
                vision_mid_ipm_num++;
            }
        }
    }

    for (i = 0; i < far_num && vision_mid_ipm_num < VISION_IPM_MAX_PTS; i++)
    {
        vision_mid_ipm[vision_mid_ipm_num][0] = s_far_pts[i][0];
        vision_mid_ipm[vision_mid_ipm_num][1] = s_far_pts[i][1];
        vision_mid_ipm_num++;
    }
}

/* 环岛入环：在原图上方扫描环内侧分岔白道并映射到逆透视（左环扫最左白道，右环扫最右白道，避免误拉直行主路） */
static int16 Vision_ScanRingFarMid(int8 ring_dir, float far_pts[][2], int16 max_out)
{
    int16 r;
    int16 cnt = 0;

    for (r = 74; r >= VISION_OFFLINE_DEFAULT && cnt < max_out; r -= 2)
    {
        int16 lx = -1, rx = -1, x;

        if (ring_dir < 0)
        {
            /* 左环：自左向右找第一段独立白道 */
            for (x = 2; x <= (int16)(IMG_W - 3); x++)
            {
                if (vision_bin[r][x] == 1U)
                {
                    lx = x;
                    while (x <= (int16)(IMG_W - 3) && vision_bin[r][x] == 1U) x++;
                    rx = (int16)(x - 1);
                    break;
                }
            }
        }
        else
        {
            /* 右环：自右向左找第一段独立白道 */
            for (x = (int16)(IMG_W - 3); x >= 2; x--)
            {
                if (vision_bin[r][x] == 1U)
                {
                    rx = x;
                    while (x >= 2 && vision_bin[r][x] == 1U) x--;
                    lx = (int16)(x + 1);
                    break;
                }
            }
        }

        if (lx >= 2 && rx > lx)
        {
            int16 w = (int16)(rx - lx);
            if (w >= 14 && w <= 105)
            {
                float ox, oy;
                float mx = 0.5f * (float)(lx + rx);
                if (Vision_PointToIPM(mx, (float)r, &ox, &oy))
                {
                    uint8 on_inner = (ring_dir < 0) ? (uint8)(ox <= 70.0f) : (uint8)(ox >= 118.0f);
                    if (on_inner && oy >= 12.0f && oy <= 95.0f)
                    {
                        far_pts[cnt][0] = ox;
                        far_pts[cnt][1] = oy;
                        cnt++;
                    }
                }
            }
        }
    }
    return cnt;
}

/* 通用逆透视拉通补线：从起点 (x0, y0) 按 3cm 间距直线插值到 far_pts[0]，再拼接整条远端中线 */
static void Vision_ConnectStartToFar(float x0, float y0, const float far_pts[][2], int16 far_num)
{
    int16 i;
    float x1 = far_pts[0][0];
    float y1 = far_pts[0][1];
    float dx = x1 - x0;
    float dy = y1 - y0;
    float dist = sqrtf(dx * dx + dy * dy);
    int16 steps = (int16)(dist / VISION_IPM_RESAMPLE_DIST);

    vision_mid_ipm_num = 0;
    vision_mid_ipm[vision_mid_ipm_num][0] = x0;
    vision_mid_ipm[vision_mid_ipm_num][1] = y0;
    vision_mid_ipm_num++;

    if (steps > 1)
    {
        float inv_steps = 1.0f / (float)steps;
        for (i = 1; i < steps && vision_mid_ipm_num < VISION_IPM_MAX_PTS; i++)
        {
            float t = (float)i * inv_steps;
            vision_mid_ipm[vision_mid_ipm_num][0] = x0 + dx * t;
            vision_mid_ipm[vision_mid_ipm_num][1] = y0 + dy * t;
            vision_mid_ipm_num++;
        }
    }

    for (i = 0; i < far_num && vision_mid_ipm_num < VISION_IPM_MAX_PTS; i++)
    {
        vision_mid_ipm[vision_mid_ipm_num][0] = far_pts[i][0];
        vision_mid_ipm[vision_mid_ipm_num][1] = far_pts[i][1];
        vision_mid_ipm_num++;
    }
}

/* 逆透视等距点集直线度判别：仅检查近中段前 28 点（~84 cm），避免远处弯道污染环岛对侧直道判别 */
static uint8 Vision_IsStraight(const float pts[][2], int16 num)
{
    float x1, y1, x2, y2, a, b, c, norm, sum_d;
    int16 i, cnt, n_use;

    if (num < 14)
    {
        return 0U;
    }

    n_use = (num > 28) ? 28 : num;
    x1 = pts[1][0];
    y1 = pts[1][1];
    x2 = pts[n_use - 2][0];
    y2 = pts[n_use - 2][1];
    a  = y1 - y2;
    b  = x2 - x1;
    c  = x1 * y2 - x2 * y1;
    norm = sqrtf(a * a + b * b);
    if (norm < 1.0e-4f)
    {
        return 0U;
    }

    sum_d = 0.0f;
    cnt   = 0;
    for (i = 2; i < (int16)(n_use - 2); i++)
    {
        sum_d += fabsf(a * pts[i][0] + b * pts[i][1] + c) / norm;
        cnt++;
    }

    return (cnt > 0 && (sum_d / (float)cnt) <= 2.2f) ? 1U : 0U;
}

/* 逆透视路障（红砖）检测：一侧直道且前方有效赛道宽度缩窄至 <= 37 cm（返回 0=无, 1=左路障, 2=右路障） */
static uint8 Vision_DetectObstacle(void)
{
    int16 i, j;
    int16 narrow_cnt = 0;
    float max_left_inward  = 0.0f;
    float max_right_inward = 0.0f;
    float left_base_x, right_base_x;

    if (vision_status.left_L_idx >= 0 || vision_status.right_L_idx >= 0)
    {
        return 0U;
    }
    if (!vision_status.left_straight && !vision_status.right_straight)
    {
        return 0U;
    }
    if (vision_left_res_num < 8 || vision_right_res_num < 8)
    {
        return 0U;
    }

    left_base_x  = vision_left_res[0][0];
    right_base_x = vision_right_res[0][0];

    for (i = 0; i < vision_left_res_num; i++)
    {
        float yl = vision_left_res[i][1];
        float xl = vision_left_res[i][0];
        if (yl < 35.0f || yl > 110.0f) continue;

        for (j = 0; j < vision_right_res_num; j++)
        {
            float yr = vision_right_res[j][1];
            if (fabsf(yr - yl) <= 2.5f)
            {
                float xr = vision_right_res[j][0];
                float w  = xr - xl;
                if (w >= 15.0f && w <= VISION_IPM_OBSTACLE_WID_MAX)
                {
                    float li = xl - left_base_x;
                    float ri = right_base_x - xr;
                    if (li > max_left_inward)  max_left_inward  = li;
                    if (ri > max_right_inward) max_right_inward = ri;
                    narrow_cnt++;
                }
                break;
            }
        }
    }

    if (narrow_cnt < 3)
    {
        return 0U;
    }

    if (vision_status.left_straight && !vision_status.right_straight)
    {
        return 2U; /* 左侧直道、右侧缩窄 -> 右侧红砖，向左避让 */
    }
    if (vision_status.right_straight && !vision_status.left_straight)
    {
        return 1U; /* 右侧直道、左侧缩窄 -> 左侧红砖，向右避让 */
    }
    return (max_right_inward >= max_left_inward) ? 2U : 1U;
}

static uint8  s_ring_exit_lock    = 0U;
static uint8  s_ring_open_cnt     = 0U;
static uint8  s_ring_inner_cnt    = 0U;
static uint8  s_ring_use_inner    = 0U;
static float  s_ring_back_cm      = 0.0f;
static float  s_ring_entry_x0     = 94.0f;
static float  s_ring_loop_dx_sum  = 0.0f;
static uint16 s_ring_loop_dx_cnt  = 0U;

/* 停车或重新发车时彻底复位环岛状态机，防止残留状态或搬车误触带入下一圈 */
void Vision_ResetRingState(void)
{
    vision_status.ring_state     = VISION_RING_NONE;
    vision_status.ring_dir       = 0;
    vision_status.ring_enter_src = 0U;
    vision_status.ring_dist_cm   = 0.0f;
    vision_status.ring_yaw_deg   = 0.0f;
    s_ring_exit_lock             = 0U;
    s_ring_open_cnt              = 0U;
    s_ring_inner_cnt             = 0U;
    s_ring_use_inner             = 0U;
    s_ring_back_cm               = 0.0f;
    s_ring_loop_dx_sum           = 0.0f;
    s_ring_loop_dx_cnt           = 0U;
}

/* 编码器里程累加（每 5ms 在主循环 PIT 节拍调用，单位 cm） */
void Vision_AddOdomCm(float delta_cm)
{
    if (vision_status.ring_state != VISION_RING_NONE)
    {
        if (delta_cm > 0.0f)
        {
            vision_status.ring_dist_cm += delta_cm;
            s_ring_back_cm = 0.0f;
        }
        else if (delta_cm < 0.0f)
        {
            s_ring_back_cm += (-delta_cm);
            /* 往后拉车超过 15cm 时自动复位环岛状态，方便反复手推调试 */
            if (s_ring_back_cm >= 15.0f)
            {
                vision_status.ring_state     = VISION_RING_NONE;
                vision_status.ring_dir       = 0;
                vision_status.ring_enter_src = 0U;
                vision_status.ring_dist_cm   = 0.0f;
                vision_status.ring_yaw_deg   = 0.0f;
                s_ring_exit_lock             = 0U;
                s_ring_open_cnt              = 0U;
                s_ring_inner_cnt             = 0U;
                s_ring_use_inner             = 0U;
                s_ring_back_cm               = 0.0f;
                return;
            }
        }

        /* 安全超时复位：兼容大环周长（R=120cm 时周长 ~754cm），防止拎车或异常跑偏导致状态卡死 */
        if (vision_status.ring_dist_cm > 900.0f)
        {
            vision_status.ring_state     = VISION_RING_NONE;
            vision_status.ring_dir       = 0;
            vision_status.ring_enter_src = 0U;
            vision_status.ring_dist_cm   = 0.0f;
            vision_status.ring_yaw_deg   = 0.0f;
            s_ring_exit_lock             = 0U;
            s_ring_open_cnt              = 0U;
            s_ring_inner_cnt             = 0U;
            s_ring_use_inner             = 0U;
            s_ring_back_cm               = 0.0f;
            s_ring_loop_dx_sum           = 0.0f;
            s_ring_loop_dx_cnt           = 0U;
        }
    }
}

/* 陀螺仪 Z 轴偏航角累加（保留遥测记录；my_zf 五状态环岛全程纯视觉，不依赖陀螺仪） */
void Vision_AddGyroYawDeg(float delta_deg)
{
    if (vision_status.ring_state >= VISION_RING_ENTER &&
        vision_status.ring_state <= VISION_RING_EXIT)
    {
        vision_status.ring_yaw_deg += delta_deg;
    }
}

/* 三次贝塞尔曲线生成平滑入环/出环引导中线：P0(起点)->P1(车头切向)->P2(曲率过渡)->P3(目标点) */
static void Vision_BuildCubicBezier(float x0, float y0,
                                    float x1, float y1,
                                    float x2, float y2,
                                    float x3, float y3)
{
    int16 k;
    vision_mid_ipm_num = 0;
    for (k = 0; k <= 20 && vision_mid_ipm_num < VISION_IPM_MAX_PTS; k++)
    {
        float t  = (float)k * 0.05f;
        float u  = 1.0f - t;
        float b0 = u * u * u;
        float b1 = 3.0f * u * u * t;
        float b2 = 3.0f * u * t * t;
        float b3 = t * t * t;
        vision_mid_ipm[vision_mid_ipm_num][0] = b0 * x0 + b1 * x1 + b2 * x2 + b3 * x3;
        vision_mid_ipm[vision_mid_ipm_num][1] = b0 * y0 + b1 * y1 + b2 * y2 + b3 * y3;
        vision_mid_ipm_num++;
    }
}

/* 选用指定侧中线到 vision_mid_ipm（use_left=1 选左中线，0 选右中线） */
static void Vision_SelectSideMid(uint8 use_left)
{
    if (use_left && vision_mid_left_num > 0)
    {
        memcpy(vision_mid_ipm, vision_mid_left, (size_t)vision_mid_left_num * sizeof(vision_mid_ipm[0]));
        vision_mid_ipm_num = vision_mid_left_num;
    }
    else if (!use_left && vision_mid_right_num > 0)
    {
        memcpy(vision_mid_ipm, vision_mid_right, (size_t)vision_mid_right_num * sizeof(vision_mid_ipm[0]));
        vision_mid_ipm_num = vision_mid_right_num;
    }
    else if (vision_mid_left_num >= vision_mid_right_num && vision_mid_left_num > 0)
    {
        memcpy(vision_mid_ipm, vision_mid_left, (size_t)vision_mid_left_num * sizeof(vision_mid_ipm[0]));
        vision_mid_ipm_num = vision_mid_left_num;
    }
    else if (vision_mid_right_num > 0)
    {
        memcpy(vision_mid_ipm, vision_mid_right, (size_t)vision_mid_right_num * sizeof(vision_mid_ipm[0]));
        vision_mid_ipm_num = vision_mid_right_num;
    }
    else
    {
        vision_mid_ipm_num = 0;
    }
}

/* 逆透视后 3 状态切边环岛逻辑（参考 CYH-NYY，左右完全对称；返回 1 表示本帧由环岛接管中线） */
static uint8 Vision_UpdateRingStateMachine(void)
{
    /* 状态 0：检测入环（连续 2 帧防抖，防 90° 弯瞬时单帧 L 拐点误触） */
    if (vision_status.ring_state == VISION_RING_NONE)
    {
        static uint8 s_ring_cand_cnt = 0U;
        static int8  s_ring_cand_dir = 0;
        int8 cand_dir = 0;

        if (vision_status.obstacle_side == 0U)
        {
            if (vision_status.right_straight &&
                (vision_status.right_L_idx < 0 || vision_status.right_L_idx > 36) &&
                vision_status.left_L_idx >= 0 && vision_status.left_L_idx <= 20)
            {
                cand_dir = -1; /* 左环岛 */
            }
            else if (vision_status.left_straight &&
                     (vision_status.left_L_idx < 0 || vision_status.left_L_idx > 36) &&
                     vision_status.right_L_idx >= 0 && vision_status.right_L_idx <= 20)
            {
                cand_dir = 1;  /* 右环岛 */
            }
        }

        if (cand_dir != 0 && cand_dir == s_ring_cand_dir)
        {
            s_ring_cand_cnt++;
        }
        else if (cand_dir != 0)
        {
            s_ring_cand_dir = cand_dir;
            s_ring_cand_cnt = 1U;
        }
        else
        {
            s_ring_cand_dir = 0;
            s_ring_cand_cnt = 0U;
        }

        if (s_ring_cand_cnt >= 2U)
        {
            vision_status.ring_state     = VISION_RING_APPROACH;
            vision_status.ring_dir       = s_ring_cand_dir;
            vision_status.ring_enter_src = 0U;
            vision_status.ring_dist_cm   = 0.0f;
            vision_status.ring_yaw_deg   = 0.0f;
            s_ring_exit_lock             = 0U;
            s_ring_open_cnt              = 0U;
            s_ring_inner_cnt             = 0U;
            s_ring_use_inner             = 0U;
            s_ring_back_cm               = 0.0f;
            s_ring_cand_cnt              = 0U;
            s_ring_cand_dir              = 0;
        }
    }

    if (vision_status.ring_state == VISION_RING_NONE)
    {
        return 0U;
    }

    /* 状态 1：三段式标准入环确认（过第 1 缺口[出环口] -> 见环岛内圆弧 -> 抵达第 2 缺口[真实入环口]才切入） */
    if (vision_status.ring_state == VISION_RING_APPROACH)
    {
        uint8 bottom_open;
        int16 inner_num = (vision_status.ring_dir < 0) ? vision_mid_left_num : vision_mid_right_num;

        if (vision_status.ring_dir < 0)
        {
            bottom_open = (uint8)((!vision_status.start_left_found || vision_status.start_left_y < 105) &&
                                  vision_rows[114].is_left_find == 'W' &&
                                  vision_rows[115].is_left_find == 'W' &&
                                  vision_rows[116].is_left_find == 'W');
        }
        else
        {
            bottom_open = (uint8)((!vision_status.start_right_found || vision_status.start_right_y < 105) &&
                                  vision_rows[114].is_right_find == 'W' &&
                                  vision_rows[115].is_right_find == 'W' &&
                                  vision_rows[116].is_right_find == 'W');
        }

        /* 过出环口与内岛弧期间始终沿外侧直道行驶 */
        Vision_SelectSideMid((vision_status.ring_dir < 0) ? 0U : 1U);

        /* 纯视觉防误入环：
         * 1) 双侧同时为长直道（str==11 连续 3 帧）-> 主直道退环；
         * 2) 外侧连续 3 帧不再是直道（!outer_straight）-> 普通 90° 弯秒退，防误减速 */
        {
            static uint8 s_both_str_cnt = 0U;
            static uint8 s_outer_curve_cnt = 0U;
            uint8 outer_straight = (vision_status.ring_dir < 0)
                                       ? vision_status.right_straight
                                       : vision_status.left_straight;

            if (vision_status.left_straight && vision_status.right_straight) s_both_str_cnt++;
            else s_both_str_cnt = 0U;

            if (!outer_straight) s_outer_curve_cnt++;
            else s_outer_curve_cnt = 0U;

            if (s_both_str_cnt >= 3U || s_outer_curve_cnt >= 3U)
            {
                s_both_str_cnt           = 0U;
                s_outer_curve_cnt        = 0U;
                vision_status.ring_state = VISION_RING_NONE;
                vision_status.ring_dir   = 0;
                s_ring_use_inner         = 0U;
                return 0U;
            }
        }

        if (s_ring_use_inner == 0U)
        {
            /* 状态1A双侧同时检出L拐点 -> 确认为斜十字，立刻退环交还十字补线 */
            if (vision_status.left_L_idx >= 0 && vision_status.right_L_idx >= 0)
            {
                vision_status.ring_state = VISION_RING_NONE;
                vision_status.ring_dir   = 0;
                return 0U;
            }
            /* 阶段 1A：等待第 1 缺口（出环口）真正断开（inner_num<=8）再切阶段1B，防出弯误判导致从第1缺口逆行入环 */
            if (bottom_open && inner_num <= 8) s_ring_open_cnt++; else s_ring_open_cnt = 0U;
            if (s_ring_open_cnt >= 2U)
            {
                s_ring_use_inner           = 1U;
                vision_status.ring_dist_cm = 0.0f;
                s_ring_open_cnt            = 0U;
                s_ring_inner_cnt           = 0U;
            }
            else if (vision_status.ring_dist_cm >= 180.0f)
            {
                vision_status.ring_state = VISION_RING_NONE;
                vision_status.ring_dir   = 0;
                return 0U;
            }
        }
        else if (s_ring_use_inner == 1U)
        {
            /* 阶段 1B：直行通过第 1 缺口，纯视觉等待内岛圆弧进入近端（y>=82 且 >14 点，连续两帧闭口），与 1C 的 <=14 无重叠防弯道误穿透 */
            uint8 inner_near = (vision_status.ring_dir < 0)
                                   ? (uint8)(vision_status.start_left_found && vision_status.start_left_y >= 82)
                                   : (uint8)(vision_status.start_right_found && vision_status.start_right_y >= 82);
            if (!bottom_open && inner_near && inner_num > 14) s_ring_inner_cnt++; else s_ring_inner_cnt = 0U;
            if (s_ring_inner_cnt >= 2U)
            {
                s_ring_use_inner           = 2U;
                vision_status.ring_dist_cm = 0.0f;
                s_ring_open_cnt            = 0U;
                s_ring_inner_cnt           = 0U;
            }
            else if (vision_status.ring_dist_cm >= 240.0f)
            {
                vision_status.ring_state = VISION_RING_NONE;
                vision_status.ring_dir   = 0;
                return 0U;
            }
            return 1U;
        }
        else if (s_ring_use_inner == 2U)
        {
            /* 阶段 1C：纯视觉精准入环（零距离门槛，适配大小环）——内岛圆弧缩至 <=10 点或底边开口立即切入状态 2 并当帧打舵 */
            if (bottom_open || inner_num <= 10)
            {
                vision_status.ring_enter_src = 1U;
                vision_status.ring_state     = VISION_RING_ENTER;
                vision_status.ring_dist_cm   = 0.0f;
                vision_status.ring_yaw_deg   = 0.0f;
                s_ring_open_cnt              = 0U;
                s_ring_inner_cnt             = 0U;
                s_ring_use_inner             = 0U;
                s_ring_loop_dx_sum           = 0.0f;
                s_ring_loop_dx_cnt           = 0U;
                s_ring_entry_x0 = (vision_status.ipm_aim_valid) ? vision_status.ipm_aim_x : 94.0f;
                /* 不 return，直接落入下方 VISION_RING_ENTER 当帧立即输出入环转向线 */
            }
            else if (vision_status.ring_dist_cm >= 260.0f)
            {
                vision_status.ring_state = VISION_RING_NONE;
                vision_status.ring_dir   = 0;
                return 0U;
            }
            else
            {
                return 1U;
            }
        }
        else
        {
            return 1U;
        }
    }

    /* 状态 2（my_zf 5->6->7）：优先类十字扫描环内远端分岔拉通补线，扫不到时退回对称内切引导线 */
    if (vision_status.ring_state == VISION_RING_ENTER)
    {
        static float s_ring_far[VISION_IPM_MAX_PTS][2];
        int16 outer_num = (vision_status.ring_dir < 0) ? vision_mid_right_num : vision_mid_left_num;
        int16 far_num   = Vision_ScanRingFarMid(vision_status.ring_dir, s_ring_far, VISION_IPM_MAX_PTS);

        if (far_num >= 4)
        {
            vision_status.ring_enter_src = 3U;
            Vision_ConnectStartToFar(s_ring_entry_x0, 115.0f, s_ring_far, far_num);
        }
        else
        {
            float x0 = s_ring_entry_x0;
            float x3 = 94.0f + ((vision_status.ring_dir < 0) ? -52.0f : 52.0f);
            /* 三次贝塞尔入环：P1 沿车头直行切向，P2 缓弯过渡到环内目标点 P3，消除舵机突打 */
            Vision_BuildCubicBezier(x0, 115.0f,
                                    x0, 92.0f,
                                    x0 + 0.55f * (x3 - x0), 68.0f,
                                    x3, 55.0f);
        }

        if (s_ring_use_inner == 0U)
        {
            /* 阶段 2A（my_zf 5->6）：等待外侧直道因车头转向而消失/大幅变短 */
            if (outer_num < 10 || vision_status.ring_dist_cm >= 45.0f)
            {
                s_ring_use_inner = 1U;
                s_ring_open_cnt  = 0U;
            }
        }
        else
        {
            /* 阶段 2B（my_zf 6->7）：外侧环岛圆弧重新连续出现 -> 确认已进环，切状态 3 */
            if (outer_num >= 16) s_ring_open_cnt++; else s_ring_open_cnt = 0U;
            if (s_ring_open_cnt >= 2U || vision_status.ring_dist_cm >= 110.0f)
            {
                vision_status.ring_state   = VISION_RING_IN;
                vision_status.ring_dist_cm = 0.0f;
                s_ring_open_cnt            = 0U;
                s_ring_inner_cnt           = 0U;
                s_ring_use_inner           = 0U;
            }
        }
        return 1U;
    }

    /* 状态 3（my_zf 7->8）：环内纯视觉沿外弧绕圈，实时自测曲率并检测外侧出环 L 拐点 */
    if (vision_status.ring_state == VISION_RING_IN)
    {
        uint8 inner_left = (vision_status.ring_dir < 0) ? 1U : 0U;
        uint8 outer_left = (vision_status.ring_dir < 0) ? 0U : 1U;
        int16 outer_L    = (vision_status.ring_dir < 0) ? vision_status.right_L_idx : vision_status.left_L_idx;
        int16 inner_num  = (vision_status.ring_dir < 0) ? vision_mid_left_num : vision_mid_right_num;

        Vision_SelectSideMid(outer_left);

        /* 进入环内稳态绕圈（>=40cm）后，持续测量本环在 y=55 处的真实曲率偏移（零陀螺仪、适配大小环） */
        if (vision_status.ring_dist_cm >= 40.0f && vision_mid_ipm_num >= 8)
        {
            int16 i, best_i = -1;
            float best_dy = 1.0e6f;
            for (i = 0; i < vision_mid_ipm_num; i++)
            {
                float dy = fabsf(vision_mid_ipm[i][1] - 55.0f);
                if (dy < best_dy)
                {
                    best_dy = dy;
                    best_i  = i;
                }
            }
            if (best_i >= 0 && best_dy <= 15.0f)
            {
                float px = vision_mid_ipm[best_i][0];
                float dx = (vision_status.ring_dir < 0) ? (94.0f - px) : (px - 94.0f);
                if (dx >= 15.0f && dx <= 75.0f)
                {
                    s_ring_loop_dx_sum += dx;
                    s_ring_loop_dx_cnt++;
                }
            }
        }

        (void)inner_left;
        (void)inner_num;
        if (vision_mid_ipm_num < 4)
        {
            /* 外线短暂丢失时直接按本环自测曲率续圆，绝不切回内岛中线防猛打反向满舵 */
            float loop_dx = (s_ring_loop_dx_cnt >= 5U)
                                ? (s_ring_loop_dx_sum / (float)s_ring_loop_dx_cnt)
                                : 42.0f;
            float x0 = 94.0f;
            float y0 = 115.0f;
            float x1;
            float y1 = 55.0f;
            int16 k;
            if (loop_dx < 24.0f) loop_dx = 24.0f;
            if (loop_dx > 68.0f) loop_dx = 68.0f;
            x1 = 94.0f + ((vision_status.ring_dir < 0) ? -loop_dx : loop_dx);
            vision_mid_ipm_num = 0;
            for (k = 0; k <= 20 && vision_mid_ipm_num < VISION_IPM_MAX_PTS; k++)
            {
                float t = (float)k * 0.05f;
                vision_mid_ipm[vision_mid_ipm_num][0] = x0 + (x1 - x0) * t;
                vision_mid_ipm[vision_mid_ipm_num][1] = y0 + (y1 - y0) * t;
                vision_mid_ipm_num++;
            }
        }

        /* 大小环不敏感出环拐点检测：有陀螺仪按偏航角 >=110° 门控，无陀螺仪退回 >=50cm，外侧近处 L 拐点一出现立刻切出环 */
        {
            float abs_yaw = fabsf(vision_status.ring_yaw_deg);
            uint8 exit_ready = (abs_yaw > 1.0f)
                                   ? (uint8)(abs_yaw >= 110.0f)
                                   : (uint8)(vision_status.ring_dist_cm >= 50.0f);
            if (exit_ready && outer_L >= 0 && outer_L <= 20)
            {
                s_ring_open_cnt++;
            }
            else
            {
                s_ring_open_cnt = 0U;
            }
            if (s_ring_open_cnt >= 2U || (exit_ready && outer_L >= 0 && outer_L <= 14))
            {
                vision_status.ring_state   = VISION_RING_EXIT;
                vision_status.ring_dist_cm = 0.0f;
                s_ring_open_cnt            = 0U;
                s_ring_inner_cnt           = 0U;
                s_ring_use_inner           = 0U;
            }
        }
        return 1U;
    }

    /* 状态 4（my_zf 8->9）：前半程按本环实测曲率过出环缺口，后半程扫到远端主直道即类十字拉通回正 */
    if (vision_status.ring_state == VISION_RING_EXIT)
    {
        static float s_exit_far[VISION_IPM_MAX_PTS][2];
        int16 outer_num = (vision_status.ring_dir < 0) ? vision_mid_right_num : vision_mid_left_num;
        int16 outer_L   = (vision_status.ring_dir < 0) ? vision_status.right_L_idx : vision_status.left_L_idx;
        uint8 used_far  = 0U;

        if (s_ring_use_inner == 1U)
        {
            int16 far_num = Vision_ScanCrossFarMid(s_exit_far, VISION_IPM_MAX_PTS);
            if (far_num >= 5 && s_exit_far[0][1] <= 95.0f &&
                s_exit_far[0][0] >= 45.0f && s_exit_far[0][0] <= 143.0f)
            {
                vision_status.ring_enter_src = 4U;
                Vision_ConnectStartToFar(94.0f, 115.0f, s_exit_far, far_num);
                used_far = 1U;
            }
        }

        if (!used_far)
        {
            float exit_dx = (s_ring_loop_dx_cnt >= 5U)
                                ? (s_ring_loop_dx_sum / (float)s_ring_loop_dx_cnt)
                                : 46.0f;
            float x3;

            if (exit_dx < 24.0f) exit_dx = 24.0f;
            if (exit_dx > 68.0f) exit_dx = 68.0f;
            x3 = 94.0f + ((vision_status.ring_dir < 0) ? -exit_dx : exit_dx);
            /* 三次贝塞尔出环：车刚出环内圆弧，P1/P2 延续本环曲率切向（0.40/0.75），保证 50cm 预瞄角稳在 ~24.5° 不飘出外沿 */
            Vision_BuildCubicBezier(94.0f, 115.0f,
                                    94.0f + 0.40f * (x3 - 94.0f), 95.0f,
                                    94.0f + 0.75f * (x3 - 94.0f), 75.0f,
                                    x3, 55.0f);
        }

        if (s_ring_use_inner == 0U)
        {
            /* 阶段 4A：先确认正在通过外侧出环大缺口（外侧点数骤降或行驶 >=45cm） */
            if (outer_num < 12 || vision_status.ring_dist_cm >= 45.0f)
            {
                s_ring_use_inner = 1U;
                s_ring_open_cnt  = 0U;
            }
        }
        else
        {
            /* 阶段 4B（my_zf 8->9）：外侧主直道完整恢复（>=28点且无外拐点连续2帧）-> 切状态 5 */
            if (outer_num >= 28 && outer_L < 0) s_ring_open_cnt++; else s_ring_open_cnt = 0U;
            if (s_ring_open_cnt >= 2U || vision_status.ring_dist_cm >= 180.0f)
            {
                vision_status.ring_state   = VISION_RING_LEAVE;
                vision_status.ring_dist_cm = 0.0f;
                s_ring_open_cnt            = 0U;
                s_ring_use_inner           = 0U;
            }
        }
        return 1U;
    }

    /* 状态 5（my_zf 9->0）：出环回主直道冷却，沿外侧直边走 55cm 防重入 */
    if (vision_status.ring_state == VISION_RING_LEAVE)
    {
        Vision_SelectSideMid((vision_status.ring_dir < 0) ? 0U : 1U);

        if (vision_status.ring_dist_cm >= 55.0f)
        {
            vision_status.ring_state   = VISION_RING_NONE;
            vision_status.ring_dir     = 0;
            vision_status.ring_dist_cm = 0.0f;
            vision_status.ring_yaw_deg = 0.0f;
            s_ring_exit_lock           = 0U;
            s_ring_open_cnt            = 0U;
            s_ring_inner_cnt           = 0U;
            s_ring_use_inner           = 0U;
            s_ring_loop_dx_sum         = 0.0f;
            s_ring_loop_dx_cnt         = 0U;
        }
        return 1U;
    }

    return 0U;
}

/* 逆透视点集流水线：三角滤波 -> 等距重采样 -> L 拐点/路障检测 -> 单边法向平移中线 */
static void Vision_BuildIpmCenterline(void)
{
    float half_w = VISION_IPM_ROAD_WIDTH_PX * 0.5f;
    int16 left_use_num;
    int16 right_use_num;

    vision_status.left_L_idx     = -1;
    vision_status.right_L_idx    = -1;
    vision_status.left_straight  = 0U;
    vision_status.right_straight = 0U;
    vision_status.obstacle_side  = 0U;
    vision_status.cross_active   = 0U;

    Vision_BlurPoints(vision_left_ipm, s_left_blur, vision_left_ipm_num, 7);
    Vision_BlurPoints(vision_right_ipm, s_right_blur, vision_right_ipm_num, 7);

    vision_left_res_num = Vision_ResamplePoints(s_left_blur, vision_left_ipm_num,
                                                vision_left_res, VISION_IPM_MAX_PTS,
                                                VISION_IPM_RESAMPLE_DIST);
    vision_right_res_num = Vision_ResamplePoints(s_right_blur, vision_right_ipm_num,
                                                 vision_right_res, VISION_IPM_MAX_PTS,
                                                 VISION_IPM_RESAMPLE_DIST);

    vision_status.left_straight  = Vision_IsStraight(vision_left_res, vision_left_res_num);
    vision_status.right_straight = Vision_IsStraight(vision_right_res, vision_right_res_num);

    /* 检测向外拐出的 L 形直角拐点，提前 2 点截断，避开三角滤波在拐角处产生的微弯 */
    vision_status.left_L_idx  = Vision_FindOutwardLCorner(vision_left_res, vision_left_res_num,
                                                          s_left_ang, s_left_nms, -1.0f);
    vision_status.right_L_idx = Vision_FindOutwardLCorner(vision_right_res, vision_right_res_num,
                                                          s_right_ang, s_right_nms, 1.0f);

    if (vision_status.left_L_idx >= 0)
    {
        left_use_num = (vision_status.left_L_idx >= 2) ? (int16)(vision_status.left_L_idx - 1) : 1;
    }
    else
    {
        left_use_num = vision_left_res_num;
    }

    if (vision_status.right_L_idx >= 0)
    {
        right_use_num = (vision_status.right_L_idx >= 2) ? (int16)(vision_status.right_L_idx - 1) : 1;
    }
    else
    {
        right_use_num = vision_right_res_num;
    }

    vision_mid_left_num = Vision_TrackSideMid(vision_left_res, left_use_num,
                                              vision_mid_left, VISION_IPM_MAX_PTS,
                                              2, half_w, 1.0f);
    vision_mid_right_num = Vision_TrackSideMid(vision_right_res, right_use_num,
                                               vision_mid_right, VISION_IPM_MAX_PTS,
                                               2, half_w, -1.0f);

    /* 环岛 5 状态机优先接管中线 */
    if (Vision_UpdateRingStateMachine())
    {
        return;
    }

    if (vision_mid_left_num >= vision_mid_right_num && vision_mid_left_num > 0)
    {
        memcpy(vision_mid_ipm, vision_mid_left, (size_t)vision_mid_left_num * sizeof(vision_mid_ipm[0]));
        vision_mid_ipm_num = vision_mid_left_num;
    }
    else if (vision_mid_right_num > 0)
    {
        memcpy(vision_mid_ipm, vision_mid_right, (size_t)vision_mid_right_num * sizeof(vision_mid_ipm[0]));
        vision_mid_ipm_num = vision_mid_right_num;
    }
    else
    {
        vision_mid_ipm_num = 0;
    }

    /* 十字阶段 1：必须双侧同时检测到 L 拐点才触发十字拉通补线（避免单侧 L 拐点的圆环误触发抖动） */
    if (vision_status.left_L_idx >= 0 && vision_status.right_L_idx >= 0)
    {
        vision_status.cross_active = 1U;
        Vision_ConnectCrossToFar();
    }
    /* 十字阶段 2：车体进入十字正中、底边双侧全开丢线时，直接拉取上方远端出口中线 */
    else if (vision_mid_ipm_num < 6 && vision_status.longest_top_row < 60)
    {
        vision_status.cross_active = 2U;
        vision_mid_ipm_num = Vision_ScanCrossFarMid(vision_mid_ipm, VISION_IPM_MAX_PTS);
    }
}

/* 在逆透视中线点集上按物理预瞄距离 lookahead_cm（1px=1cm）选取纯跟踪预瞄点 */
uint8 Vision_GetIpmAimPoint(float origin_x, float origin_y, float lookahead_cm,
                            float *out_x, float *out_y)
{
    int16 i;
    int16 best_idx = -1;
    float best_err = 1.0e9f;

    if (vision_mid_ipm_num <= 0)
    {
        vision_status.ipm_aim_valid = 0U;
        return 0U;
    }

    /* 优先找第一个距离原点 >= lookahead_cm 的中线点，保证沿赛道向前瞄准 */
    for (i = 0; i < vision_mid_ipm_num; i++)
    {
        float dx = vision_mid_ipm[i][0] - origin_x;
        float dy = vision_mid_ipm[i][1] - origin_y;
        float dist = sqrtf(dx * dx + dy * dy);
        if (dist >= lookahead_cm)
        {
            best_idx = i;
            break;
        }
        if (fabsf(dist - lookahead_cm) < best_err)
        {
            best_err = fabsf(dist - lookahead_cm);
            best_idx = i;
        }
    }

    if (best_idx < 0)
    {
        best_idx = (int16)(vision_mid_ipm_num - 1);
    }

    *out_x = vision_mid_ipm[best_idx][0];
    *out_y = vision_mid_ipm[best_idx][1];
    vision_status.ipm_aim_x     = *out_x;
    vision_status.ipm_aim_y     = *out_y;
    vision_status.ipm_aim_valid = 1U;

    /* 同步叠画本帧纯跟踪预瞄十字准星，保证 IPM 截图里中线与准星严格同帧 */
    if (vision_status.vis_mode == VISION_VIS_IPM)
    {
        int16 ax = (int16)(*out_x + 0.5f);
        int16 ay = (int16)(*out_y + 0.5f);
        int16 k;
        for (k = -4; k <= 4; k++)
        {
            if (ax + k >= 0 && ax + k < IMG_W && ay >= 0 && ay < IMG_H)
            {
                vision_vis[ay][ax + k] = 255U;
            }
            if (ax >= 0 && ax < IMG_W && ay + k >= 0 && ay + k < IMG_H)
            {
                vision_vis[ay + k][ax] = 255U;
            }
        }
    }
    return 1U;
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
    /* 底行出画时向上回退搜索（row 114..81），避免车身轻微偏斜导致整侧直道边线丢失 */
    if (!vision_status.start_left_found)
    {
        for (r = (int16)(start_row - 3); r >= 81; r -= 3)
        {
            if (vision_bin[r][best_col] == 0U)
            {
                continue;
            }
            for (x = best_col; x >= 2; x--)
            {
                if (vision_bin[r][x] == 1U && vision_bin[r][x - 1] == 0U)
                {
                    vision_status.start_left_x     = x;
                    vision_status.start_left_y     = r;
                    vision_status.start_left_found = 1U;
                    break;
                }
            }
            if (vision_status.start_left_found)
            {
                break;
            }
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
    if (!vision_status.start_right_found)
    {
        for (r = (int16)(start_row - 3); r >= 81; r -= 3)
        {
            if (vision_bin[r][best_col] == 0U)
            {
                continue;
            }
            for (x = best_col; x <= (int16)(IMG_W - 3); x++)
            {
                if (vision_bin[r][x] == 1U && vision_bin[r][x + 1] == 0U)
                {
                    vision_status.start_right_x     = x;
                    vision_status.start_right_y     = r;
                    vision_status.start_right_found = 1U;
                    break;
                }
            }
            if (vision_status.start_right_found)
            {
                break;
            }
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

        /* 叠画重采样后的左右边线点集（左=185，右=135） */
        for (i = 0; i < vision_left_res_num; i++)
        {
            int16 px = (int16)(vision_left_res[i][0] + 0.5f);
            int16 py = (int16)(vision_left_res[i][1] + 0.5f);
            if (px >= 1 && px < (IMG_W - 1) && py >= 0 && py < IMG_H)
            {
                vision_vis[py][px]     = 185U;
                vision_vis[py][px - 1] = 185U;
            }
        }
        for (i = 0; i < vision_right_res_num; i++)
        {
            int16 px = (int16)(vision_right_res[i][0] + 0.5f);
            int16 py = (int16)(vision_right_res[i][1] + 0.5f);
            if (px >= 1 && px < (IMG_W - 1) && py >= 0 && py < IMG_H)
            {
                vision_vis[py][px]     = 135U;
                vision_vis[py][px + 1] = 135U;
            }
        }

        /* 叠画法向平移生成的逆透视中线（255 纯白 2x2 亮点，便于检验贴合度） */
        for (i = 0; i < vision_mid_ipm_num; i++)
        {
            int16 px = (int16)(vision_mid_ipm[i][0] + 0.5f);
            int16 py = (int16)(vision_mid_ipm[i][1] + 0.5f);
            if (px >= 1 && px < (IMG_W - 1) && py >= 1 && py < (IMG_H - 1))
            {
                vision_vis[py][px]     = 255U;
                vision_vis[py][px - 1] = 255U;
                vision_vis[py - 1][px] = 255U;
            }
        }

        /* 若检测到左右 L 形直角拐点，在拐点处画 5x5 空心亮框便于验证 */
        if (vision_status.left_L_idx >= 0 && vision_status.left_L_idx < vision_left_res_num)
        {
            int16 lx = (int16)(vision_left_res[vision_status.left_L_idx][0] + 0.5f);
            int16 ly = (int16)(vision_left_res[vision_status.left_L_idx][1] + 0.5f);
            int16 k;
            for (k = -2; k <= 2; k++)
            {
                if (lx + k >= 0 && lx + k < IMG_W)
                {
                    if (ly - 2 >= 0) vision_vis[ly - 2][lx + k] = 255U;
                    if (ly + 2 < IMG_H) vision_vis[ly + 2][lx + k] = 255U;
                }
                if (ly + k >= 0 && ly + k < IMG_H)
                {
                    if (lx - 2 >= 0) vision_vis[ly + k][lx - 2] = 255U;
                    if (lx + 2 < IMG_W) vision_vis[ly + k][lx + 2] = 255U;
                }
            }
        }
        if (vision_status.right_L_idx >= 0 && vision_status.right_L_idx < vision_right_res_num)
        {
            int16 rx = (int16)(vision_right_res[vision_status.right_L_idx][0] + 0.5f);
            int16 ry = (int16)(vision_right_res[vision_status.right_L_idx][1] + 0.5f);
            int16 k;
            for (k = -2; k <= 2; k++)
            {
                if (rx + k >= 0 && rx + k < IMG_W)
                {
                    if (ry - 2 >= 0) vision_vis[ry - 2][rx + k] = 255U;
                    if (ry + 2 < IMG_H) vision_vis[ry + 2][rx + k] = 255U;
                }
                if (ry + k >= 0 && ry + k < IMG_H)
                {
                    if (rx - 2 >= 0) vision_vis[ry + k][rx - 2] = 255U;
                    if (rx + 2 < IMG_W) vision_vis[ry + k][rx + 2] = 255U;
                }
            }
        }

        /* 若检测到红砖路障，在画面左上角(左路障)或右上角(右路障)画 6x6 亮块指示 */
        if (vision_status.obstacle_side != 0U)
        {
            int16 bx = (vision_status.obstacle_side == 1U) ? 4 : (int16)(IMG_W - 10);
            int16 br, bc;
            for (br = 4; br < 10; br++)
            {
                for (bc = bx; bc < bx + 6; bc++)
                {
                    vision_vis[br][bc] = 255U;
                }
            }
        }

        /* 环岛状态指示：在顶部中央画 ring_state (1~5) 个亮块，方便实时数当前处于第几阶段 */
        if (vision_status.ring_state != VISION_RING_NONE)
        {
            uint8 s;
            for (s = 0U; s < vision_status.ring_state && s < 5U; s++)
            {
                int16 sx = (int16)(76 + (int16)s * 8);
                int16 sr, sc;
                for (sr = 4; sr < 9; sr++)
                {
                    for (sc = sx; sc < sx + 5; sc++)
                    {
                        vision_vis[sr][sc] = 255U;
                    }
                }
            }
        }

        /* 预瞄点十字准星由 Vision_GetIpmAimPoint() 在计算完本帧预瞄点后同帧叠画 */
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
    memset(vision_left_res, 0, sizeof(vision_left_res));
    memset(vision_right_res, 0, sizeof(vision_right_res));
    memset(vision_mid_left, 0, sizeof(vision_mid_left));
    memset(vision_mid_right, 0, sizeof(vision_mid_right));
    memset(vision_mid_ipm, 0, sizeof(vision_mid_ipm));
    memset(vision_rows, 0, sizeof(vision_rows));
    memset(&vision_status, 0, sizeof(vision_status));
    vision_left_num        = 0;
    vision_right_num       = 0;
    vision_left_ipm_num    = 0;
    vision_right_ipm_num   = 0;
    vision_left_res_num    = 0;
    vision_right_res_num   = 0;
    vision_mid_left_num    = 0;
    vision_mid_right_num   = 0;
    vision_mid_ipm_num     = 0;
    vision_status.offline     = VISION_OFFLINE_DEFAULT;
    vision_status.vis_mode    = VISION_VIS_BINARY;
    vision_status.left_L_idx  = -1;
    vision_status.right_L_idx = -1;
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
    Vision_ProjectMazeToRows();
    Vision_TriangularFilter();
    Vision_TransformEdgesIPM();
    Vision_BuildIpmCenterline();
    Vision_CalcMidError();
    Vision_RenderOverlay(src_gray);
}
