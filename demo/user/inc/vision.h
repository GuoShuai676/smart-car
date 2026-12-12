#ifndef SMART_CAR_VISION_H
#define SMART_CAR_VISION_H

#include "main.h"

/* ============================================================================
 * 基础二值化与找中线模块（参考 my_zf，适配 188x120，纯单精度 float）
 * ============================================================================ */

#define VISION_OFFLINE_DEFAULT      (20)        /* 顶边截止行（跳过顶部实验室背景） */
#define VISION_SCAN_INTERVAL        (10)        /* 上一行边线 +-10 像素追逐区间 */
#define VISION_THRE_STATIC_MIN      (80U)       /* 大津法阈值静态下限 */
#define VISION_THRE_DETACH_MAX      (240U)      /* 大津法统计上限（抑制过曝极亮点） */

#define VISION_VIS_BINARY           (0U)        /* 二值化底图 + 画线 */
#define VISION_VIS_GRAY             (1U)        /* 原灰度底图 + 画线 */
#define VISION_VIS_IPM              (2U)        /* 边界点集逆透视俯视图（1 像素 = 1 cm） */
#define VISION_MAX_PTS              (200)       /* 单侧 4 方向左右手迷宫爬线最大点数 */
#define VISION_IPM_MAX_PTS          (80)        /* 等距重采样后的单侧最大点数 */
#define VISION_IPM_ROAD_WIDTH_PX    (45.0f)     /* 逆透视俯视图赛道标准宽（45 cm = 45 px） */
#define VISION_IPM_RESAMPLE_DIST    (3.0f)      /* 等距重采样间距（3.0 cm = 3.0 px） */
#define VISION_IPM_OBSTACLE_WID_MAX (37.0f)     /* 路障判别最大赛道宽度阈值（cm，正常 45cm） */
#define VISION_IPM_OBSTACLE_OFFSET  (13.0f)     /* 避障时贴安全直边的法向平移距离（cm） */

#define VISION_RING_NONE            (0U)        /* 0=非环岛 */
#define VISION_RING_APPROACH        (1U)        /* 1=发现环岛，三段式过出环口与内岛 (my_zf 1->2) */
#define VISION_RING_ENTER           (2U)        /* 2=入环切入，纯视觉外弧丢失->恢复确认进环 (my_zf 5->6) */
#define VISION_RING_IN              (3U)        /* 3=环内纯视觉绕圈，自测曲率并检测外侧出环拐点 (my_zf 7) */
#define VISION_RING_EXIT            (4U)        /* 4=出环补线，纯视觉等待外侧直道恢复 (my_zf 8) */
#define VISION_RING_LEAVE           (5U)        /* 5=出环回主直道冷却防重入 (my_zf 9) */
#define VISION_RING_ACTIVE          VISION_RING_ENTER

typedef struct
{
    int16 left_border;              /* 左边界列号 [1 .. IMG_W-2] */
    int16 right_border;             /* 右边界列号 [1 .. IMG_W-2] */
    int16 center;                   /* 中线列号 */
    int16 wide;                     /* 赛道宽度 */
    uint8 is_left_find;             /* 'T'正常边 / 'W'丢边 / 'H'大跳变 */
    uint8 is_right_find;            /* 'T'正常边 / 'W'丢边 / 'H'大跳变 */
} VisionRowInfo;

typedef struct
{
    uint8  threshold;               /* 当前帧大津法阈值 */
    uint8  vis_mode;                /* 显示底图模式：0=二值化+线，1=原灰度+线 */
    int16  offline;                 /* 有效顶行 */
    int16  longest_col;             /* 最长白列所在列号 */
    int16  longest_top_row;         /* 最长白列到达的最高行号（越小越长） */
    int16  start_left_x;            /* 左边线起扫点 X（列） */
    int16  start_left_y;            /* 左边线起扫点 Y（行） */
    uint8  start_left_found;        /* 左起扫点有效标志 */
    int16  start_right_x;           /* 右边线起扫点 X（列） */
    int16  start_right_y;           /* 右边线起扫点 Y（行） */
    uint8  start_right_found;       /* 右起扫点有效标志 */
    int16  left_lost_cnt;           /* 左丢边行数 */
    int16  right_lost_cnt;          /* 右丢边行数 */
    int16  both_lost_cnt;           /* 双边丢边行数 */
    float  mid_error;               /* 中线偏差（右偏为正，左偏为负） */
    float  ipm_aim_x;               /* 逆透视纯跟踪预瞄点 X（1px=1cm） */
    float  ipm_aim_y;               /* 逆透视纯跟踪预瞄点 Y（1px=1cm） */
    uint8  ipm_aim_valid;           /* 预瞄点有效标志 */
    int16  left_L_idx;              /* 左边线 L 拐点索引（重采样点集），-1 表示无 */
    int16  right_L_idx;             /* 右边线 L 拐点索引（重采样点集），-1 表示无 */
    uint8  left_straight;           /* 左边线逆透视直道标志 */
    uint8  right_straight;          /* 右边线逆透视直道标志 */
    uint8  obstacle_side;           /* 路障侧别：0=无，1=左侧路障(向右避)，2=右侧路障(向左避) */
    uint8  cross_active;            /* 十字补线激活标志（0=正常，1=入十字截断外推，2=十字中段拉远端） */
    uint8  ring_state;              /* 环岛状态机：0~3 */
    int8   ring_dir;                /* 环岛方向：-1=左环，+1=右环，0=无 */
    uint8  ring_enter_src;          /* 状态1->2触发源：0=无，1=底边开口连续确认，2=内弧连续确认 */
    float  ring_dist_cm;            /* 当前环岛阶段累计里程（cm） */
    float  ring_yaw_deg;            /* 环岛 Z 轴陀螺仪累计偏航角（度，左转为正） */
} VisionStatus;

extern uint8          vision_bin[IMG_H][IMG_W];     /* 二值化图：0=黑，1=白 */
extern uint8          vision_vis[IMG_H][IMG_W];     /* 叠加边线/中线的可视化灰度图（发 VOFA+ / 屏幕） */
extern float          vision_left_pts[VISION_MAX_PTS][2];  /* 左手迷宫爬线点集 [0]=x, [1]=y */
extern float          vision_right_pts[VISION_MAX_PTS][2]; /* 右手迷宫爬线点集 [0]=x, [1]=y */
extern int16          vision_left_num;              /* 左边线点集数量 */
extern int16          vision_right_num;             /* 右边线点集数量 */
extern float          vision_left_ipm[VISION_MAX_PTS][2];  /* 逆透视左边线点集 [0]=X, [1]=Y (1px=1cm) */
extern float          vision_right_ipm[VISION_MAX_PTS][2]; /* 逆透视右边线点集 [0]=X, [1]=Y (1px=1cm) */
extern int16          vision_left_ipm_num;          /* 逆透视左边线点数 */
extern int16          vision_right_ipm_num;         /* 逆透视右边线点数 */
extern float          vision_left_res[VISION_IPM_MAX_PTS][2];  /* 滤波+等距重采样左边线 */
extern float          vision_right_res[VISION_IPM_MAX_PTS][2]; /* 滤波+等距重采样右边线 */
extern int16          vision_left_res_num;          /* 重采样左边线点数 */
extern int16          vision_right_res_num;         /* 重采样右边线点数 */
extern float          vision_mid_left[VISION_IPM_MAX_PTS][2];  /* 左边线法向平移 22.5cm 中线 */
extern float          vision_mid_right[VISION_IPM_MAX_PTS][2]; /* 右边线法向平移 22.5cm 中线 */
extern int16          vision_mid_left_num;          /* 左平移中线点数 */
extern int16          vision_mid_right_num;         /* 右平移中线点数 */
extern float          vision_mid_ipm[VISION_IPM_MAX_PTS][2];   /* 当前选用的逆透视中线 */
extern int16          vision_mid_ipm_num;           /* 当前逆透视中线点数 */
extern VisionRowInfo  vision_rows[IMG_H];           /* 逐行扫线结果 */
extern VisionStatus   vision_status;                /* 整帧状态与中线偏差 */

void  Vision_Init(void);
void  Vision_SetVisMode(uint8 mode);
void  Vision_AddOdomCm(float delta_cm);
void  Vision_AddGyroYawDeg(float delta_deg);
void  Vision_ResetRingState(void);
uint8 Vision_PointToIPM(float src_x, float src_y, float *dst_x, float *dst_y);
uint8 Vision_GetIpmAimPoint(float origin_x, float origin_y, float lookahead_cm,
                            float *out_x, float *out_y);
void  Vision_Process(const uint8 src_gray[IMG_H][IMG_W]);

#endif /* SMART_CAR_VISION_H */
