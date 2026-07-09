/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "elrs.h"
#include "speed.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
extern ADC_HandleTypeDef hadc1;
extern DMA_HandleTypeDef hdma_adc1;
volatile uint16_t adc_buf[4];

/*
 * 版本标记：outer_inner_position_loop_v8_2026_07_08
 * 用途：外环管中心/幅度/同步补偿，内环管每翼ADC位置闭环。
 */

/*
 * 仿生蝴蝶飞行控制说明
 * 1. Mode == 2：飞行/扑翼模式。本版只在该分支加入位置 PID。
 * 2. Mode == 1：立翅/中位保持模式，使用慢速目标斜坡 + 强力位置跟随。
 * 3. Mode == 0：平翅/收姿态模式，使用慢速目标斜坡 + 强力位置跟随。
 * 4. Switch == 0：安全关闭，全部 PWM 清零。
 */

// 全局状态标志
volatile uint8_t  dir[4] = {1,1,1,1};               // 0=ADC增大方向, 1=ADC减小方向, 2=高阻停止, 3=主动刹车
volatile uint8_t  dir_changed[4];
volatile uint8_t  all_in_position[4];
volatile uint8_t  prev_zone[4];
volatile uint8_t  global_target_zone = 0;              // 飞行模式下的扑翼相位：0/1交替
volatile uint16_t threshold_low[4]  = {CH0_TARGET_LOW,  CH1_TARGET_LOW,  CH2_TARGET_LOW,  CH3_TARGET_LOW};
volatile uint16_t threshold_high[4] = {CH0_TARGET_HIGH, CH1_TARGET_HIGH, CH2_TARGET_HIGH, CH3_TARGET_HIGH};

/* ===================== 飞行/扇动模式：统一节拍 + 四路独立PID + 前馈 =====================
 * 只作用于 Mode == 2；Mode == 0/1 保持原来的平翅/立翅逻辑。
 * 极限压榨版不再等待端点，不再让快翅膀等慢翅膀，而是用统一时间节拍强制四翼同相扑动。
 * 目标：固定中心、固定相位、接近全占空比输出；端点检测只用于越界保护，不作为主换向条件。
 */
#define FLY_PWM_MAX             19700    // TIM2/TIM3 ARR=19999；约98.5%占空比，匹配可飞版本的0~19999标尺
#define FLY_PWM_MIN              8400    // ARR=19999下约42%占空比，保持v2等效力度
#define FLY_DEADBAND_ADC            8    // 极小死区，尽量不让端点附近发软
#define FLY_TURN_OFFSET_LIMIT     100    // 遥控转向微调最大ADC偏置，来自CH1/Yaw
#define FLY_PID_I_LIMIT          5000    // ARR改为19999后，积分限幅同步放大

// 统一扑翼频率。大力版先降低到约4.55Hz，优先让翅膀打出足够幅度和力；稳定后再逐步提频。
#define FLY_CYCLE_MS              220U
#define FLY_HALF_CYCLE_MS         (FLY_CYCLE_MS / 2U)

// 前馈负责“有劲地扇”，PID只负责修正每个翅膀的跟踪误差。
#define FLY_FF_PWM              15200    // ARR=19999下保持v2等效基础扑动力
#define FLY_EDGE_BOOST_PWM       1600    // 换向瞬间破静摩擦补力，叠加后会被FLY_PWM_MAX限幅
#define FLY_EDGE_BOOST_MS          45U
#define FLY_LAG_BOOST_ADC          80    // 误差稍大就额外补力，避免加翅膀后跟不上
#define FLY_LAG_BOOST_PWM        4400
#define FLY_FORCE_REVERSE_ADC      40    // 极限版以固定相位为主；只有严重偏离轨迹才单翼反向纠偏
#define FLY_HARD_LIMIT_MARGIN      55    // 只作越界保护，不作为正常换向条件

/* 固定中心对称轨迹版：不改变220ms周期和原有基础前馈力度。
 * 逻辑：目标中心严格固定在 threshold_low/high 的中点；
 * 飞行目标在 low_target 与 high_target 之间按三角轨迹连续变化，
 * 每个周期两次穿过固定中位 ADC，避免原来“端点跳变式追踪”导致实际中心游走。
 */
#define FLY_CENTER_LOCK_DEADBAND_ADC    40
#define FLY_CENTER_OBS_MIN_SPAN_ADC    500
#define FLY_CENTER_PUSH_KP               8
#define FLY_CENTER_PUSH_LIMIT_PWM      3000

/* 固定中心轨迹 + 刹车版。
 * 目的：不改220ms频率、不降低远离目标时的基础扇动力；只在已经接近轨迹目标、
 * 但实际翅膀仍在继续向前冲时，短时间反向制动/降前馈，减少每拍过冲累积。
 */
#define FLY_SOFT_ZONE_ADC               45
#define FLY_SOFT_PWM                 16400
#define FLY_SOFT_KP                     12
#define FLY_BRAKE_ZONE_ADC              20
#define FLY_BRAKE_PWM                12400
#define FLY_BRAKE_VEL_ADC_PER_LOOP       8
#define FLY_BRAKE_MIN_PHASE_MS          12U
#define FLY_SOFT_ENABLE                 0    // 极限压榨：不主动降前馈，端点只靠硬限位保护
#define FLY_BRAKE_ENABLE                0    // 极限压榨：不主动刹车，避免把能量耗在制动上
#define FLY_STALL_BOOST_ADC           220    // 误差很大且速度很小时认为负载拖住，直接满PWM
#define FLY_STALL_VEL_ADC_PER_LOOP      2

// 整数PID：PWM修正 = Kp*err + Ki*sum(err)/16 + Kd*d_err
#define FLY_PID_KP                  8
#define FLY_PID_KI                  0
#define FLY_PID_KD                  0

// 平翅/立翅模式：强力但慢速切换。
// 思路：目标值慢慢从当前位置斜坡移动到最终姿态；电机用较大PWM/比例补力去追随这个慢目标。
#define POSE_PWM_MIN             1600    // ARR=19999下保持v2等效占空比
#define POSE_PWM_MAX            3200    // ARR=19999下保持v2等效占空比
#define POSE_DEAD_ZONE             100    // 姿态到位死区
#define POSE_RAMP_ADC_PER_MS        1U   // 姿态目标斜坡速度：约500 ADC/0.25s，越小切换越慢
#define POSE_PID_KP                16    // ARR改为19999后同步放大
#define POSE_LAG_BOOST_ADC        180    // 姿态误差较大时额外补力
#define POSE_LAG_BOOST_PWM       2000

typedef struct
{
    int32_t integral;
    int16_t prev_error;
    uint8_t initialized;
} PosPID_t;

static PosPID_t fly_pid[4];
static uint8_t last_mode = 0xFF;
static uint8_t last_fly_zone = 0xFF;
static uint16_t pwm_now[4] = {0, 0, 0, 0};
static uint32_t fly_phase_start_tick = 0;
static uint16_t adc_filtered[4] = {2048, 2048, 2048, 2048};

// 扇动调试量：Keil Debug里可以直接看 fly_target_now / fly_track_error_now / pwm_now。
static uint16_t fly_target_now[4] = {0, 0, 0, 0};
static int16_t  fly_track_error_now[4] = {0, 0, 0, 0};
static uint8_t  fly_desired_dir_now[4] = {0, 0, 0, 0};

// 真实端点标定版：由 threshold_low/high 的中点加 trim 得到实测摆正中心。
// 目标中心：右前2230、左后2150、左前1875、右后2030。后续直线校准时再微调。
// 当前实机“摆正中心”ADC：CH0=右前，CH1=左后，CH2=左前，CH3=右后。
// 本版飞行外环严格围绕这四个中心做对称行程，不再用机械上下端点平均值当中心。
static const uint16_t fly_center_cal_adc[4] = {2250, 2180, 2000, 2050};
static int16_t fly_center_trim[4] = {0, 0, 0, 0};
static int16_t fly_amp_trim[4]    = {0, 0, 0, 0};    // 保留给连续轨迹旧函数使用；端点外环使用EP_*幅度
static int16_t fly_pwm_trim[4]    = {0, 0, 0, 0};
static uint16_t fly_phase_trim_ms[4] = {0, 0, 0, 0};

// 固定中心锁定调试量：Debug中重点看 measured_center / center_error。
// 目标中心不再自适应漂移；若实际中心偏移，只通过方向补力纠偏。
static volatile uint16_t fly_low_target_now[4]     = {0, 0, 0, 0};
static volatile uint16_t fly_high_target_now[4]    = {0, 0, 0, 0};
static volatile uint16_t fly_fixed_center_now[4]   = {0, 0, 0, 0};
static volatile uint16_t fly_measured_center[4]    = {0, 0, 0, 0};
static volatile int16_t  fly_center_error_now[4]   = {0, 0, 0, 0};
static volatile int16_t  fly_center_error_lpf[4]   = {0, 0, 0, 0};
static uint16_t fly_cycle_min[4] = {4095, 4095, 4095, 4095};
static uint16_t fly_cycle_max[4] = {0, 0, 0, 0};
static uint32_t fly_last_cycle_index = 0;
static uint8_t  fly_center_observer_initialized = 0;

// 速度估计与刹车调试量：>0 表示ADC正在增大，<0 表示ADC正在减小。
static uint16_t fly_adc_prev[4] = {2048, 2048, 2048, 2048};
static volatile int16_t fly_adc_velocity[4] = {0, 0, 0, 0};
static volatile uint8_t fly_brake_active_now[4] = {0, 0, 0, 0};


/* ===================== V4：小范围端点闭环扑翼状态机 =====================
 * 逻辑目标：
 * 1) 不再按固定时间/余弦轨迹直接换向；每一拍都等待电位器反馈确认“到位”。
 * 2) 四路共用一个全局扑翼相位：DOWN 或 UP。快的翅膀到位后停住等慢的，避免相位散掉。
 * 3) 下扇行程和PWM都大于上扇：下扇做功，上扇只复位，减少上扇抵消升力。
 * 4) 保留超时保护：某一路没到位也不能一直堵转，超时后强制换向并在调试量中标记。
 *
 * 方向约定：你们已实测“下扇 = ADC增大”，所以 fly_down_is_high_side 全部为1。
 * 若后续发现某一路电位器/连杆方向相反，只改 fly_down_is_high_side 对应通道即可。
 */
#define EP_SYMMETRIC_AMP_ADC         525     // 围绕当前实测摆正中心的基础对称幅度
#define EP_DOWN_AMP_ADC              300
#define EP_UP_AMP_ADC                800
#define EP_TARGET_MARGIN_ADC         120     // 离机械实测端点留安全边距，防止顶死限位
#define EP_REACHED_TOL_ADC            45     // 端点到位容差；太大中心会虚，太小容易堵转等待
#define EP_REACHED_COUNT               2     // 连续N次采样到位才确认
#define EP_SWITCH_REACHED_MIN          4     // 内外环版：原则上四翼都到位才换向；timeout作保护
#define EP_CONTROL_DEADBAND_ADC       12
#define EP_DOWN_MIN_MS                18U
#define EP_UP_MIN_MS                  18U
#define EP_DOWN_TIMEOUT_MS           120U    // 半拍保护；稳定后可逐步降到105~110ms提频
#define EP_UP_TIMEOUT_MS             120U
#define EP_EDGE_BOOST_MS              28U

#define EP_DOWN_PWM_MIN            14500     // 位置内环基础前馈，外环会按实际中心/幅度自动补PWM
#define EP_DOWN_PWM_MAX            19850
#define EP_UP_PWM_MIN              14500
#define EP_UP_PWM_MAX              19850
#define EP_PWM_KP                     20     // 内环P：目标误差越大，PWM越大
#define EP_PWM_KD_VEL                  0     // 暂不把D直接进PWM；用近端主动刹车处理过冲
#define EP_DOWN_LAG_BOOST_ADC         90
#define EP_DOWN_LAG_BOOST_PWM       3200
#define EP_UP_LAG_BOOST_ADC           90
#define EP_UP_LAG_BOOST_PWM         3200
#define EP_STALL_VEL_ADC_PER_LOOP      2
#define EP_STALL_ERROR_ADC           140
#define EP_NEAR_BRAKE_ZONE_ADC        55     // 接近目标且还在冲时，短刹车，不让实际中心漂移
#define EP_BRAKE_VEL_ADC_PER_LOOP      4
#define EP_ACTIVE_BRAKE_PWM        16000

// 外环：一整个扑翼周期更新一次，只修正“哪一侧更该加力”，不移动中心目标。
#define OUTER_CENTER_DEADBAND_ADC     25
#define OUTER_AMP_DEADBAND_ADC        45
#define OUTER_CENTER_GAIN_PWM          8
#define OUTER_AMP_GAIN_PWM             3
#define OUTER_STEP_LIMIT_PWM         350
#define OUTER_DIR_BOOST_MAX_PWM     3800
#define OUTER_AMP_BOOST_MAX_PWM     2200
#define OUTER_BOOST_DECAY_PWM         25

#define EP_STROKE_DOWN                 0U
#define EP_STROKE_UP                   1U

static uint8_t  ep_stroke = EP_STROKE_DOWN;
static uint32_t ep_stroke_start_tick = 0;
static uint8_t  ep_reached_count[4] = {0, 0, 0, 0};

// 0：下扇去低ADC侧；1：下扇去高ADC侧。若某一路实物相反，只改这里。
static uint8_t  fly_down_is_high_side[4] = {1,1,1,1};
static int16_t  ep_down_amp_trim[4] = {0, 0, 0, 0};
static int16_t  ep_up_amp_trim[4]   = {0, 0, 0, 0};
static int16_t  ep_pwm_trim[4]      = {0, 0, 0, 0};

// V4调试量：Keil Watch里重点看这些变量。
static volatile uint16_t ep_down_target_now[4] = {0, 0, 0, 0};
static volatile uint16_t ep_up_target_now[4]   = {0, 0, 0, 0};
static volatile uint8_t  ep_reached_now[4]     = {0, 0, 0, 0};
static volatile uint8_t  ep_all_reached_now    = 0;
static volatile uint8_t  ep_timeout_now        = 0;
static volatile uint32_t ep_stroke_elapsed_ms  = 0;
static volatile uint32_t ep_stroke_counter     = 0;

// ===================== 外环调试/自适应量 =====================
// Watch建议：outer_measured_center/outer_center_error_lpf/outer_measured_amp/outer_amp_error_lpf
// 以及 outer_pwm_boost_high/outer_pwm_boost_low。high表示ADC增大方向，low表示ADC减小方向。
static uint16_t outer_cycle_min[4] = {4095, 4095, 4095, 4095};
static uint16_t outer_cycle_max[4] = {0, 0, 0, 0};
static volatile uint16_t outer_measured_min[4]    = {0, 0, 0, 0};
static volatile uint16_t outer_measured_max[4]    = {0, 0, 0, 0};
static volatile uint16_t outer_measured_center[4] = {0, 0, 0, 0};
static volatile uint16_t outer_measured_amp[4]    = {0, 0, 0, 0};
static volatile int16_t  outer_center_error_lpf[4] = {0, 0, 0, 0};
static volatile int16_t  outer_amp_error_lpf[4]    = {0, 0, 0, 0};
static int16_t outer_pwm_boost_high[4] = {0, 0, 0, 0};
static int16_t outer_pwm_boost_low[4]  = {0, 0, 0, 0};
static int16_t outer_pwm_boost_amp[4]  = {0, 0, 0, 0};
static volatile uint32_t outer_cycle_counter = 0;

// 平翅/立翅慢速切换调试量：Keil Debug里可以看 pose_target_now。
static uint16_t pose_target_now[4] = {2048, 2048, 2048, 2048};
static uint32_t pose_last_tick = 0;
static uint8_t  pose_initialized = 0;

/* 复用“新版_带调节通道_12.1”的扑翼轨迹思想：
 * 15点余弦往返扫动，磁编码器工程用角度值；这里改成电位器ADC值。
 */
static const int16_t COS_Q15_15[9] = {
    25102, 20510, 15130, 9169, 0, -3567, -9854, -15761, -21062
};

static inline int16_t q15_mul_local(int16_t a, int16_t b)
{
    return (int16_t)(((int32_t)a * (int32_t)b) >> 15);
}

static uint8_t  fly_cos_idx = 0;
static int8_t   fly_cos_dir = 1;
static uint32_t fly_cos_next_tick = 0;
static uint16_t fly_cos_target[4] = {2048, 2048, 2048, 2048};

static void Fly_PID_Reset_All(void);

static void Fly_Cos_State_Reset(uint32_t now)
{
    fly_phase_start_tick = now;
    fly_cos_next_tick = now;
    fly_cos_idx = 0;
    fly_cos_dir = 1;
    for (uint8_t i = 0; i < 4; i++)
    {
        fly_cos_target[i] = adc_filtered[i];
        fly_target_now[i] = adc_filtered[i];
        fly_track_error_now[i] = 0;
        fly_desired_dir_now[i] = 2;
        fly_brake_active_now[i] = 0;
    }
    Fly_PID_Reset_All();
}

static void ADC_Filter_Update(void)
{
    for (uint8_t i = 0; i < 4; i++)
    {
        adc_filtered[i] = (uint16_t)(((uint32_t)adc_filtered[i] * 3U + (uint32_t)adc_buf[i]) / 4U);
    }
}



static int32_t clamp_i32(int32_t x, int32_t lo, int32_t hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static int16_t clamp_i16_i32(int32_t x, int16_t lo, int16_t hi)
{
    if (x < (int32_t)lo) return lo;
    if (x > (int32_t)hi) return hi;
    return (int16_t)x;
}

static int32_t abs_i32(int32_t x)
{
    return (x < 0) ? -x : x;
}

static void Fly_PID_Reset_One(uint8_t i)
{
    if (i < 4)
    {
        fly_pid[i].integral = 0;
        fly_pid[i].prev_error = 0;
        fly_pid[i].initialized = 0;
    }
}

static void Fly_PID_Reset_All(void)
{
    for (uint8_t i = 0; i < 4; i++)
    {
        Fly_PID_Reset_One(i);
    }
}

static int16_t Fly_Get_Fixed_Center(uint8_t motor_id)
{
    int32_t center = (int32_t)fly_center_cal_adc[motor_id]
                   + (int32_t)fly_center_trim[motor_id];
    return clamp_i16_i32(center, 100, 3995);
}

static int16_t Fly_Get_Base_Amplitude(uint8_t motor_id)
{
    int32_t amp = ((int32_t)threshold_high[motor_id] - (int32_t)threshold_low[motor_id]) / 2
                + (int32_t)fly_amp_trim[motor_id];

    // 不改变原大力版幅度，只做安全限幅，防止后续误改参数导致目标反相。
    if (amp < 300) amp = 300;
    if (amp > 1900) amp = 1900;
    return (int16_t)amp;
}

static void Fly_Center_Reset_All(void)
{
    for (uint8_t i = 0; i < 4; i++)
    {
        uint16_t a = adc_filtered[i];

        fly_cycle_min[i] = a;
        fly_cycle_max[i] = a;
        fly_measured_center[i] = a;
        fly_fixed_center_now[i] = (uint16_t)Fly_Get_Fixed_Center(i);
        fly_center_error_now[i] = 0;
        fly_center_error_lpf[i] = 0;
        fly_low_target_now[i] = 0;
        fly_high_target_now[i] = 0;
        fly_adc_prev[i] = a;
        fly_adc_velocity[i] = 0;
        fly_brake_active_now[i] = 0;
    }

    fly_last_cycle_index = 0;
    fly_center_observer_initialized = 0;
}

static void Fly_Center_Observe_And_Update(uint32_t now)
{
    uint32_t cycle_index;

    if (fly_phase_start_tick == 0U)
    {
        return;
    }

    cycle_index = (now - fly_phase_start_tick) / FLY_CYCLE_MS;

    if (!fly_center_observer_initialized)
    {
        fly_last_cycle_index = cycle_index;
        for (uint8_t i = 0; i < 4; i++)
        {
            fly_cycle_min[i] = adc_filtered[i];
            fly_cycle_max[i] = adc_filtered[i];
            fly_measured_center[i] = adc_filtered[i];
            fly_fixed_center_now[i] = (uint16_t)Fly_Get_Fixed_Center(i);
        }
        fly_center_observer_initialized = 1;
        return;
    }

    if (cycle_index != fly_last_cycle_index)
    {
        for (uint8_t i = 0; i < 4; i++)
        {
            uint16_t min_v = fly_cycle_min[i];
            uint16_t max_v = fly_cycle_max[i];
            uint16_t span = (max_v >= min_v) ? (uint16_t)(max_v - min_v) : 0U;

            if (span >= FLY_CENTER_OBS_MIN_SPAN_ADC)
            {
                int32_t measured = ((int32_t)min_v + (int32_t)max_v) / 2;
                int32_t fixed_center = (int32_t)Fly_Get_Fixed_Center(i);
                int32_t err = fixed_center - measured;
                int32_t lpf;

                fly_measured_center[i] = (uint16_t)clamp_i32(measured, 0, 4095);
                fly_fixed_center_now[i] = (uint16_t)fixed_center;
                fly_center_error_now[i] = clamp_i16_i32(err, -2048, 2047);

                // 只低通记录中心误差，供Debug判断；本版不再用误差移动目标中心。
                lpf = ((int32_t)fly_center_error_lpf[i] * 3 + err) / 4;
                fly_center_error_lpf[i] = clamp_i16_i32(lpf, -2048, 2047);
            }

            fly_cycle_min[i] = adc_filtered[i];
            fly_cycle_max[i] = adc_filtered[i];
        }

        fly_last_cycle_index = cycle_index;
    }
    else
    {
        for (uint8_t i = 0; i < 4; i++)
        {
            if (adc_filtered[i] < fly_cycle_min[i]) fly_cycle_min[i] = adc_filtered[i];
            if (adc_filtered[i] > fly_cycle_max[i]) fly_cycle_max[i] = adc_filtered[i];
        }
    }
}

static uint16_t Fly_Center_Directional_Boost(uint8_t motor_id, uint8_t out_dir)
{
    int32_t err = (int32_t)fly_center_error_lpf[motor_id];
    int32_t abs_err;
    int32_t boost;

    if (abs_i32(err) <= FLY_CENTER_LOCK_DEADBAND_ADC)
    {
        return 0;
    }

    /*
     * err = 固定中心 - 实际中心。
     * err > 0：实际中心偏低，需要加强ADC增大方向；
     * err < 0：实际中心偏高，需要加强ADC减小方向。
     * 这里只加力、不减力，所以不降低原来的频率和扇动力度。
     */
    if ((err > 0 && out_dir != 0U) || (err < 0 && out_dir != 1U))
    {
        return 0;
    }

    abs_err = abs_i32(err);
    boost = abs_err * FLY_CENTER_PUSH_KP;
    boost = clamp_i32(boost, 0, FLY_CENTER_PUSH_LIMIT_PWM);
    return (uint16_t)boost;
}

static void Fly_Velocity_Update(void)
{
    for (uint8_t i = 0; i < 4; i++)
    {
        int32_t raw_v = (int32_t)adc_filtered[i] - (int32_t)fly_adc_prev[i];
        int32_t v = ((int32_t)fly_adc_velocity[i] * 3 + raw_v) / 4;

        fly_adc_prev[i] = adc_filtered[i];
        fly_adc_velocity[i] = clamp_i16_i32(v, -32768, 32767);
    }
}

static uint16_t Fly_Soften_FF(uint16_t ff_pwm, int32_t abs_e, uint16_t half_pos_ms)
{
#if (FLY_SOFT_ENABLE == 0)
    (void)abs_e;
    (void)half_pos_ms;
    return ff_pwm;
#else
    if ((half_pos_ms <= FLY_BRAKE_MIN_PHASE_MS) || (abs_e > FLY_SOFT_ZONE_ADC))
    {
        return ff_pwm;
    }

    int32_t soft_pwm = (int32_t)FLY_SOFT_PWM + abs_e * (int32_t)FLY_SOFT_KP;
    soft_pwm = clamp_i32(soft_pwm, FLY_PWM_MIN, FLY_PWM_MAX);

    if ((int32_t)ff_pwm > soft_pwm)
    {
        return (uint16_t)soft_pwm;
    }
    return ff_pwm;
#endif
}

static uint8_t Fly_Brake_Check(uint8_t motor_id,
                               uint8_t desired_dir,
                               int16_t error,
                               int32_t abs_e,
                               uint16_t half_pos_ms,
                               uint8_t *brake_dir)
{
#if (FLY_BRAKE_ENABLE == 0)
    (void)motor_id;
    (void)error;
    (void)abs_e;
    (void)half_pos_ms;
    *brake_dir = desired_dir;
    return 0U;
#else
    int16_t v = fly_adc_velocity[motor_id];

    *brake_dir = desired_dir;

    if ((half_pos_ms <= FLY_BRAKE_MIN_PHASE_MS) || (abs_e > FLY_BRAKE_ZONE_ADC))
    {
        return 0U;
    }

    /*
     * 近轨迹刹车条件：
     * desired_dir == 0 表示节拍正在要求ADC增大；如果实际ADC也在快速增大，且已经接近目标，
     * 则短时给ADC减小方向刹车，避免惯性继续冲过目标。
     * desired_dir == 1 同理。
     * 这里只在接近轨迹目标时生效；误差一变大，立即回到原来的大前馈+PID追踪。
     */
    if ((desired_dir == 0U) && (v >= FLY_BRAKE_VEL_ADC_PER_LOOP) && (error <= (int16_t)FLY_BRAKE_ZONE_ADC))
    {
        *brake_dir = 1U;
        return 1U;
    }

    if ((desired_dir == 1U) && (v <= -(int16_t)FLY_BRAKE_VEL_ADC_PER_LOOP) && (error >= -(int16_t)FLY_BRAKE_ZONE_ADC))
    {
        *brake_dir = 0U;
        return 1U;
    }

    return 0U;
#endif
}

static uint16_t Fly_PID_Update(uint8_t motor_id, int16_t error, uint16_t ff_pwm)
{
    PosPID_t *pid = &fly_pid[motor_id];
    int32_t e = (int32_t)error;
    int32_t abs_e = abs_i32(e);

    if (abs_e <= FLY_DEADBAND_ADC)
    {
        // 轨迹跟踪模式下不让PWM归零，避免端点附近发软；只是不累积积分。
        pid->integral = 0;
        pid->prev_error = error;
        pid->initialized = 1;
        return ff_pwm;
    }

    pid->integral += e;
    pid->integral = clamp_i32(pid->integral, -FLY_PID_I_LIMIT, FLY_PID_I_LIMIT);

    int32_t de = 0;
    if (pid->initialized)
    {
        de = e - (int32_t)pid->prev_error;
    }
    else
    {
        pid->initialized = 1;
    }
    pid->prev_error = error;

    int32_t u = (int32_t)FLY_PID_KP * e
              + ((int32_t)FLY_PID_KI * pid->integral) / 16
              + (int32_t)FLY_PID_KD * de;

    int32_t pwm = (int32_t)ff_pwm + abs_i32(u);
    if (abs_e >= FLY_LAG_BOOST_ADC)
    {
        pwm += FLY_LAG_BOOST_PWM;
    }

    if (pwm < FLY_PWM_MIN) pwm = FLY_PWM_MIN;
    if (pwm > FLY_PWM_MAX) pwm = FLY_PWM_MAX;
    return (uint16_t)pwm;
}



/* 电机输出函数：保持原工程的硬件映射，不改引脚、不改外设。 */
static void Motor_Set_Output(uint8_t motor_id, uint8_t direction, uint16_t pwm)
{
    /*
     * direction: 0=ADC增大方向，1=ADC减小方向，2=双低高阻停止，3=双高主动刹车。
     * MX115真值表：AIN/BIN=LL为高阻，HH为刹车；因此端点附近可以短时用3抑制过冲。
     */
    if (direction == 2 || pwm == 0)
    {
        pwm = 0;
    }

    switch (motor_id)
    {
        case 0:
            if (direction == 0)
            {
                __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, pwm);
                __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 0);
            }
            else if (direction == 1)
            {
                __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0);
                __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, pwm);
            }
            else if (direction == 3)
            {
                __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, pwm);
                __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, pwm);
            }
            else
            {
                __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0);
                __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 0);
            }
            break;

        case 1:
            if (direction == 0)
            {
                __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, pwm);
                __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, 0);
            }
            else if (direction == 1)
            {
                __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, 0);
                __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, pwm);
            }
            else if (direction == 3)
            {
                __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, pwm);
                __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, pwm);
            }
            else
            {
                __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, 0);
                __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, 0);
            }
            break;

        case 2:
            if (direction == 0)
            {
                __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
                __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, pwm);
            }
            else if (direction == 1)
            {
                __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pwm);
                __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0);
            }
            else if (direction == 3)
            {
                __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pwm);
                __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, pwm);
            }
            else
            {
                __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
                __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0);
            }
            break;

        case 3:
            if (direction == 0)
            {
                __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 0);
                __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, pwm);
            }
            else if (direction == 1)
            {
                __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, pwm);
                __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0);
            }
            else if (direction == 3)
            {
                __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, pwm);
                __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, pwm);
            }
            else
            {
                __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 0);
                __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0);
            }
            break;

        default:
            break;
    }
}

static void Motor_Stop_All(void)
{
    for (uint8_t i = 0; i < 4; i++)
    {
        dir[i] = 2;
        pwm_now[i] = 0;
        Motor_Set_Output(i, 2, 0);
    }
}

/*
 * TIM2/TIM3 使用与可飞磁编码器版本等效的 PWM 标尺：1us/tick, ARR=19999。
 * 111 工程保持 HSI=16MHz，所以用 PSC=16-1 得到 1MHz 定时器计数；
 * 可飞版本是 SYSCLK=64MHz, PSC=64-1，本质上也是 1MHz 定时器计数。
 * 这样 CCR=0..19999 的含义与可飞版本一致，避免“分频/占空比标尺不一致”。
 */
static void Motor_PWM_Timer_MatchFlyable(void)
{
    htim2.Instance->PSC = 16 - 1;
    htim2.Instance->ARR = 20000 - 1;
    htim2.Instance->EGR = TIM_EGR_UG;

    htim3.Instance->PSC = 16 - 1;
    htim3.Instance->ARR = 20000 - 1;
    htim3.Instance->EGR = TIM_EGR_UG;
}

static uint16_t Fly_Make_Target(uint8_t motor_id, uint32_t now, uint8_t *desired_dir, uint16_t *half_pos_ms)
{
    uint32_t t;
    uint32_t in_cycle;
    uint32_t in_half;
    uint8_t half_index;
    int32_t fixed_center;
    int32_t command_center;
    int32_t amplitude;
    int32_t low_target;
    int32_t high_target;
    int32_t span;
    int32_t target;
    int16_t turn_offset = 0;  // 直线调试阶段暂时关闭Yaw中心偏置，防止左右中心点慢慢偏移

    if (fly_phase_start_tick == 0)
    {
        fly_phase_start_tick = now;
    }

    t = now - fly_phase_start_tick + fly_phase_trim_ms[motor_id];
    in_cycle = t % FLY_CYCLE_MS;
    half_index = (in_cycle >= FLY_HALF_CYCLE_MS) ? 1U : 0U;
    in_half = half_index ? (in_cycle - FLY_HALF_CYCLE_MS) : in_cycle;

    /*
     * 固定中心对称轨迹版：
     * 1) 每个翅膀的中心 ADC 固定为 threshold_low/high 的中点 + fly_center_trim；
     * 2) 目标端点固定为 center ± amplitude；
     * 3) 一个周期内目标值按三角轨迹对称穿过固定中心；
     * 4) 极限版只把这条轨迹作为纠偏参考，主换向仍由统一时间相位决定。
     */
    fixed_center = (int32_t)Fly_Get_Fixed_Center(motor_id);
    if (motor_id < 2U)
    {
        fixed_center += (int32_t)turn_offset;
    }
    else
    {
        fixed_center -= (int32_t)turn_offset;
    }

    amplitude = (int32_t)Fly_Get_Base_Amplitude(motor_id);
    command_center = fixed_center;

    low_target  = command_center - amplitude;
    high_target = command_center + amplitude;

    low_target  = clamp_i32(low_target,  100, 3995);
    high_target = clamp_i32(high_target, 100, 3995);
    if (high_target <= low_target + 100)
    {
        high_target = low_target + 100;
    }

    fly_fixed_center_now[motor_id] = (uint16_t)clamp_i32(command_center, 0, 4095);
    fly_low_target_now[motor_id] = (uint16_t)low_target;
    fly_high_target_now[motor_id] = (uint16_t)high_target;

    *half_pos_ms = (uint16_t)in_half;
    span = high_target - low_target;

    if (half_index == 0U)
    {
        /* 前半拍：从低 ADC 端点按固定斜率走到高 ADC 端点，方向为 ADC 增大。 */
        *desired_dir = 0;
        global_target_zone = 1;
        target = low_target + (span * (int32_t)in_half) / (int32_t)FLY_HALF_CYCLE_MS;
    }
    else
    {
        /* 后半拍：从高 ADC 端点按固定斜率走回低 ADC 端点，方向为 ADC 减小。 */
        *desired_dir = 1;
        global_target_zone = 0;
        target = high_target - (span * (int32_t)in_half) / (int32_t)FLY_HALF_CYCLE_MS;
    }

    return (uint16_t)clamp_i32(target, 0, 4095);
}

static uint16_t EP_Limit_Target_Inside_Window(uint8_t motor_id, int32_t target)
{
    int32_t lo = (int32_t)threshold_low[motor_id] + EP_TARGET_MARGIN_ADC;
    int32_t hi = (int32_t)threshold_high[motor_id] - EP_TARGET_MARGIN_ADC;

    if (lo < 80) lo = 80;
    if (hi > 4015) hi = 4015;
    if (hi <= lo + 80)
    {
        lo = (int32_t)threshold_low[motor_id];
        hi = (int32_t)threshold_high[motor_id];
    }

    return (uint16_t)clamp_i32(target, lo, hi);
}

static void EP_Make_Targets(uint8_t motor_id, uint16_t *down_target, uint16_t *up_target)
{
    int32_t center = (int32_t)Fly_Get_Fixed_Center(motor_id);
    int32_t down_amp = (int32_t)EP_DOWN_AMP_ADC + (int32_t)ep_down_amp_trim[motor_id];
    int32_t up_amp   = (int32_t)EP_UP_AMP_ADC   + (int32_t)ep_up_amp_trim[motor_id];
    int32_t d_target;
    int32_t u_target;

    down_amp = clamp_i32(down_amp, 120, 1200);
    up_amp   = clamp_i32(up_amp,   80, 1100);

    if (fly_down_is_high_side[motor_id])
    {
        d_target = center + down_amp;
        u_target = center - up_amp;
    }
    else
    {
        d_target = center - down_amp;
        u_target = center + up_amp;
    }

    *down_target = EP_Limit_Target_Inside_Window(motor_id, d_target);
    *up_target   = EP_Limit_Target_Inside_Window(motor_id, u_target);
}

static void Outer_Reset_All(void)
{
    for (uint8_t i = 0; i < 4; i++)
    {
        uint16_t a = adc_filtered[i];
        outer_cycle_min[i] = a;
        outer_cycle_max[i] = a;
        outer_measured_min[i] = a;
        outer_measured_max[i] = a;
        outer_measured_center[i] = (uint16_t)Fly_Get_Fixed_Center(i);
        outer_measured_amp[i] = 0;
        outer_center_error_lpf[i] = 0;
        outer_amp_error_lpf[i] = 0;
        outer_pwm_boost_high[i] = 0;
        outer_pwm_boost_low[i] = 0;
        outer_pwm_boost_amp[i] = 0;
    }
    outer_cycle_counter = 0;
}

static void Outer_Record_Current_Position(void)
{
    for (uint8_t i = 0; i < 4; i++)
    {
        uint16_t a = adc_filtered[i];
        if (a < outer_cycle_min[i]) outer_cycle_min[i] = a;
        if (a > outer_cycle_max[i]) outer_cycle_max[i] = a;
    }
}

static int16_t Outer_Approach_i16(int16_t current, int16_t target, int16_t max_step)
{
    if (current < target)
    {
        int32_t next = (int32_t)current + (int32_t)max_step;
        return (next > target) ? target : (int16_t)next;
    }
    else if (current > target)
    {
        int32_t next = (int32_t)current - (int32_t)max_step;
        return (next < target) ? target : (int16_t)next;
    }
    return current;
}

static void Outer_Update_After_Full_Cycle(void)
{
    for (uint8_t i = 0; i < 4; i++)
    {
        uint16_t min_v = outer_cycle_min[i];
        uint16_t max_v = outer_cycle_max[i];
        uint16_t span = (max_v >= min_v) ? (uint16_t)(max_v - min_v) : 0U;
        int32_t target_center = (int32_t)Fly_Get_Fixed_Center(i);
        int32_t target_amp = ((int32_t)EP_DOWN_AMP_ADC + (int32_t)ep_down_amp_trim[i]
                            + (int32_t)EP_UP_AMP_ADC   + (int32_t)ep_up_amp_trim[i]) / 2;
        int32_t measured_center;
        int32_t measured_amp;
        int32_t center_err;
        int32_t amp_err;
        int32_t lpf;
        int32_t desired_high_boost = 0;
        int32_t desired_low_boost = 0;
        int32_t desired_amp_boost = 0;

        if (span < 80U)
        {
            // 没形成有效行程，保留已有补偿但轻微衰减，避免上电瞬间误学习。
            outer_pwm_boost_high[i] = Outer_Approach_i16(outer_pwm_boost_high[i], 0, OUTER_BOOST_DECAY_PWM);
            outer_pwm_boost_low[i]  = Outer_Approach_i16(outer_pwm_boost_low[i],  0, OUTER_BOOST_DECAY_PWM);
            outer_pwm_boost_amp[i]  = Outer_Approach_i16(outer_pwm_boost_amp[i],  0, OUTER_BOOST_DECAY_PWM);
            outer_cycle_min[i] = adc_filtered[i];
            outer_cycle_max[i] = adc_filtered[i];
            continue;
        }

        measured_center = ((int32_t)min_v + (int32_t)max_v) / 2;
        measured_amp = (int32_t)span / 2;
        center_err = target_center - measured_center;
        amp_err = target_amp - measured_amp;

        outer_measured_min[i] = min_v;
        outer_measured_max[i] = max_v;
        outer_measured_center[i] = (uint16_t)clamp_i32(measured_center, 0, 4095);
        outer_measured_amp[i] = (uint16_t)clamp_i32(measured_amp, 0, 2047);

        lpf = ((int32_t)outer_center_error_lpf[i] * 3 + center_err) / 4;
        outer_center_error_lpf[i] = clamp_i16_i32(lpf, -2048, 2047);
        lpf = ((int32_t)outer_amp_error_lpf[i] * 3 + amp_err) / 4;
        outer_amp_error_lpf[i] = clamp_i16_i32(lpf, -2048, 2047);

        // 中心偏低：加强ADC增大方向；中心偏高：加强ADC减小方向。
        if (abs_i32((int32_t)outer_center_error_lpf[i]) > OUTER_CENTER_DEADBAND_ADC)
        {
            int32_t c = abs_i32((int32_t)outer_center_error_lpf[i]) * OUTER_CENTER_GAIN_PWM;
            c = clamp_i32(c, 0, OUTER_DIR_BOOST_MAX_PWM);
            if (outer_center_error_lpf[i] > 0)
            {
                desired_high_boost = c;
                desired_low_boost = 0;
            }
            else
            {
                desired_high_boost = 0;
                desired_low_boost = c;
            }
        }

        // 实际幅度不足：上下两侧都加一点力；幅度足够或过大就慢慢衰减。
        if (outer_amp_error_lpf[i] > OUTER_AMP_DEADBAND_ADC)
        {
            desired_amp_boost = (int32_t)outer_amp_error_lpf[i] * OUTER_AMP_GAIN_PWM;
            desired_amp_boost = clamp_i32(desired_amp_boost, 0, OUTER_AMP_BOOST_MAX_PWM);
        }

        outer_pwm_boost_high[i] = Outer_Approach_i16(outer_pwm_boost_high[i], (int16_t)desired_high_boost, OUTER_STEP_LIMIT_PWM);
        outer_pwm_boost_low[i]  = Outer_Approach_i16(outer_pwm_boost_low[i],  (int16_t)desired_low_boost,  OUTER_STEP_LIMIT_PWM);
        outer_pwm_boost_amp[i]  = Outer_Approach_i16(outer_pwm_boost_amp[i],  (int16_t)desired_amp_boost,  OUTER_STEP_LIMIT_PWM);

        outer_cycle_min[i] = adc_filtered[i];
        outer_cycle_max[i] = adc_filtered[i];
    }

    outer_cycle_counter++;
}

static void EP_Reset(uint32_t now)
{
    ep_stroke = EP_STROKE_DOWN;
    ep_stroke_start_tick = now;
    ep_all_reached_now = 0;
    ep_timeout_now = 0;
    ep_stroke_elapsed_ms = 0;

    for (uint8_t i = 0; i < 4; i++)
    {
        ep_reached_count[i] = 0;
        ep_reached_now[i] = 0;
        fly_target_now[i] = adc_filtered[i];
        fly_track_error_now[i] = 0;
        fly_desired_dir_now[i] = 2;
        fly_adc_prev[i] = adc_filtered[i];
        fly_adc_velocity[i] = 0;
        dir[i] = 2;
        pwm_now[i] = 0;
    }

    Fly_PID_Reset_All();
    Outer_Reset_All();
}

static void EP_Switch_Stroke(uint32_t now)
{
    uint8_t old_stroke = ep_stroke;

    // 一个完整DOWN+UP周期结束后，外环根据真实min/max修正下一周期补力。
    if (old_stroke == EP_STROKE_UP)
    {
        Outer_Update_After_Full_Cycle();
    }

    ep_stroke = (ep_stroke == EP_STROKE_DOWN) ? EP_STROKE_UP : EP_STROKE_DOWN;
    ep_stroke_start_tick = now;
    ep_stroke_counter++;
    ep_all_reached_now = 0;
    ep_timeout_now = 0;

    for (uint8_t i = 0; i < 4; i++)
    {
        ep_reached_count[i] = 0;
        ep_reached_now[i] = 0;
        Fly_PID_Reset_One(i);
    }
}

static uint8_t EP_Target_Is_High_Side(uint8_t motor_id, uint8_t stroke)
{
    if (stroke == EP_STROKE_DOWN)
    {
        return fly_down_is_high_side[motor_id] ? 1U : 0U;
    }
    else
    {
        return fly_down_is_high_side[motor_id] ? 0U : 1U;
    }
}

static uint8_t EP_Check_Reached(uint8_t motor_id, uint16_t target, uint8_t target_is_high_side)
{
    uint16_t pos = adc_filtered[motor_id];

    if (target_is_high_side)
    {
        // 目标在高ADC侧：到达或越过 target - tol 即算到位。
        return (pos + EP_REACHED_TOL_ADC >= target) ? 1U : 0U;
    }
    else
    {
        // 目标在低ADC侧：到达或越过 target + tol 即算到位。
        return (pos <= target + EP_REACHED_TOL_ADC) ? 1U : 0U;
    }
}

static uint16_t EP_Make_PWM(uint8_t motor_id, uint8_t stroke, uint8_t out_dir, int32_t abs_e, uint32_t elapsed_ms)
{
    int32_t pwm;
    uint16_t min_pwm;
    uint16_t max_pwm;
    int32_t outer_dir_boost;

    if (stroke == EP_STROKE_DOWN)
    {
        min_pwm = EP_DOWN_PWM_MIN;
        max_pwm = EP_DOWN_PWM_MAX;
        pwm = (int32_t)min_pwm + abs_e * EP_PWM_KP;
        if (abs_e >= EP_DOWN_LAG_BOOST_ADC)
        {
            pwm += EP_DOWN_LAG_BOOST_PWM;
        }
    }
    else
    {
        min_pwm = EP_UP_PWM_MIN;
        max_pwm = EP_UP_PWM_MAX;
        pwm = (int32_t)min_pwm + abs_e * EP_PWM_KP;
        if (abs_e >= EP_UP_LAG_BOOST_ADC)
        {
            pwm += EP_UP_LAG_BOOST_PWM;
        }
    }

    if (elapsed_ms <= EP_EDGE_BOOST_MS)
    {
        pwm += 2200;
    }

    // 外环补偿：目标中心不变，只根据真实中心/幅度偏差给某一方向或双方向加力。
    outer_dir_boost = (out_dir == 0U) ? outer_pwm_boost_high[motor_id]
                                     : outer_pwm_boost_low[motor_id];
    pwm += outer_dir_boost;
    pwm += outer_pwm_boost_amp[motor_id];

    // 如果误差很大但电位器几乎没动，认为负载拖住；本次直接拉到上限脱困。
    if ((abs_e >= EP_STALL_ERROR_ADC) && (abs_i32(fly_adc_velocity[motor_id]) <= EP_STALL_VEL_ADC_PER_LOOP))
    {
        pwm = max_pwm;
    }

    pwm += ep_pwm_trim[motor_id];
    return (uint16_t)clamp_i32(pwm, min_pwm, max_pwm);
}

static uint8_t EP_Should_Active_Brake(uint8_t motor_id, int32_t error, int32_t abs_e)
{
    int16_t v = fly_adc_velocity[motor_id];

    if (abs_e > EP_NEAR_BRAKE_ZONE_ADC)
    {
        return 0U;
    }

    // 目标在高ADC侧，误差已经很小/略过冲，但ADC仍快速增大 -> 主动刹车。
    if ((error <= (int32_t)EP_NEAR_BRAKE_ZONE_ADC) && (v >= EP_BRAKE_VEL_ADC_PER_LOOP))
    {
        return 1U;
    }

    // 目标在低ADC侧，误差已经很小/略过冲，但ADC仍快速减小 -> 主动刹车。
    if ((error >= -(int32_t)EP_NEAR_BRAKE_ZONE_ADC) && (v <= -(int16_t)EP_BRAKE_VEL_ADC_PER_LOOP))
    {
        return 1U;
    }

    return 0U;
}

static void Fly_Mode_PID_Control(void)
{
    uint32_t now = HAL_GetTick();
    uint8_t all_reached = 1U;
    uint8_t reached_num = 0U;
    uint32_t timeout_ms;
    uint32_t min_ms;

    if (ep_stroke_start_tick == 0U)
    {
        EP_Reset(now);
    }

    Fly_Velocity_Update();
    Outer_Record_Current_Position();

    ep_stroke_elapsed_ms = now - ep_stroke_start_tick;
    timeout_ms = (ep_stroke == EP_STROKE_DOWN) ? EP_DOWN_TIMEOUT_MS : EP_UP_TIMEOUT_MS;
    min_ms     = (ep_stroke == EP_STROKE_DOWN) ? EP_DOWN_MIN_MS     : EP_UP_MIN_MS;

    for (uint8_t i = 0; i < 4; i++)
    {
        uint16_t down_target;
        uint16_t up_target;
        uint16_t target;
        uint8_t target_is_high_side;
        uint8_t reached_sample;
        int32_t error;
        int32_t abs_e;

        EP_Make_Targets(i, &down_target, &up_target);
        ep_down_target_now[i] = down_target;
        ep_up_target_now[i] = up_target;

        target = (ep_stroke == EP_STROKE_DOWN) ? down_target : up_target;
        target_is_high_side = EP_Target_Is_High_Side(i, ep_stroke);
        fly_target_now[i] = target;

        error = (int32_t)target - (int32_t)adc_filtered[i];
        abs_e = abs_i32(error);
        fly_track_error_now[i] = clamp_i16_i32(error, -32768, 32767);

        reached_sample = EP_Check_Reached(i, target, target_is_high_side);
        if ((reached_sample != 0U) && (ep_stroke_elapsed_ms >= min_ms))
        {
            if (ep_reached_count[i] < EP_REACHED_COUNT)
            {
                ep_reached_count[i]++;
            }
        }
        else
        {
            ep_reached_count[i] = 0;
        }

        ep_reached_now[i] = (ep_reached_count[i] >= EP_REACHED_COUNT) ? 1U : 0U;
        if (ep_reached_now[i] == 0U)
        {
            all_reached = 0U;
        }
        else
        {
            reached_num++;
        }

        if (EP_Should_Active_Brake(i, error, abs_e))
        {
            // 接近目标但还在冲，用MX115双高刹车抑制过冲；不是长期堵转。
            dir[i] = 3U;
            pwm_now[i] = EP_ACTIVE_BRAKE_PWM;
            fly_brake_active_now[i] = 1U;
        }
        else if ((ep_reached_now[i] != 0U) || (abs_e <= EP_CONTROL_DEADBAND_ADC))
        {
            dir[i] = 2U;
            pwm_now[i] = 0;
            fly_brake_active_now[i] = 0U;
        }
        else
        {
            dir[i] = (error > 0) ? 0U : 1U;   // 0=ADC增大，1=ADC减小，沿用原MX115输出映射
            pwm_now[i] = EP_Make_PWM(i, ep_stroke, dir[i], abs_e, ep_stroke_elapsed_ms);
            fly_brake_active_now[i] = 0U;
        }

        fly_desired_dir_now[i] = dir[i];
    }

    ep_all_reached_now = all_reached;
    ep_timeout_now = (ep_stroke_elapsed_ms >= timeout_ms) ? 1U : 0U;

    // 内外环版：正常四翼都到位才换向；若到不了，靠timeout强制换向保护。
    if ((reached_num >= EP_SWITCH_REACHED_MIN) || (ep_timeout_now != 0U))
    {
        EP_Switch_Stroke(now);
    }
}

static void Pose_Mode_Reset_To_Current(void)
{
    for (uint8_t i = 0; i < 4; i++)
    {
        pose_target_now[i] = adc_filtered[i];
    }
    pose_last_tick = HAL_GetTick();
    pose_initialized = 1;
}

static uint16_t Pose_Step_Target(uint16_t current, uint16_t final_target, uint32_t max_step)
{
    if (current < final_target)
    {
        uint32_t next = (uint32_t)current + max_step;
        return (next >= final_target) ? final_target : (uint16_t)next;
    }
    else if (current > final_target)
    {
        if ((uint32_t)(current - final_target) <= max_step)
        {
            return final_target;
        }
        return (uint16_t)((uint32_t)current - max_step);
    }
    else
    {
        return current;
    }
}

static void Pose_Mode_Control(uint16_t target0, uint16_t target1, uint16_t target2, uint16_t target3)
{
    uint16_t final_target[4] = {target0, target1, target2, target3};
    uint32_t now = HAL_GetTick();

    if (!pose_initialized)
    {
        Pose_Mode_Reset_To_Current();
        now = pose_last_tick;
    }

    uint32_t dt_ms = now - pose_last_tick;
    if (dt_ms > 50U)
    {
        dt_ms = 50U;  // 防止调试暂停/卡顿后目标突然大跳变
    }
    if (dt_ms == 0U)
    {
        dt_ms = 1U;
    }
    pose_last_tick = now;

    uint32_t max_step = dt_ms * POSE_RAMP_ADC_PER_MS;
    if (max_step == 0U)
    {
        max_step = 1U;
    }

    for (uint8_t i = 0; i < 4; i++)
    {
        pose_target_now[i] = Pose_Step_Target(pose_target_now[i], final_target[i], max_step);

        int16_t error = (int16_t)((int32_t)pose_target_now[i] - (int32_t)adc_filtered[i]);
        int32_t abs_e = abs_i32((int32_t)error);

        if (abs_e <= POSE_DEAD_ZONE)
        {
            dir[i] = 2;
            pwm_now[i] = 0;
        }
        else
        {
            dir[i] = (error > 0) ? 0U : 1U;

            int32_t pwm = (int32_t)POSE_PWM_MIN + abs_e * POSE_PID_KP;
            if (abs_e >= POSE_LAG_BOOST_ADC)
            {
                pwm += POSE_LAG_BOOST_PWM;
            }
            pwm_now[i] = (uint16_t)clamp_i32(pwm, POSE_PWM_MIN, POSE_PWM_MAX);
        }
    }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
//        // 清除可能残留的复位标志
//        __HAL_RCC_CLEAR_RESET_FLAGS();
//        // 请求系统复位
//        __disable_irq();
//        __DSB();
//        SCB->AIRCR = (0x5FA << SCB_AIRCR_VECTKEY_Pos)
//                     | SCB_AIRCR_SYSRESETREQ_Msk;
//        __DSB();
//        __ISB();
//        while(1);   // 等待复位
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */
  
  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  HAL_Delay (5000);
  MX_USART1_UART_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  Motor_PWM_Timer_MatchFlyable(); // TIM2/TIM3改为1us计数、ARR=19999，匹配可飞版本PWM标尺
  MX_TIM1_Init();
  MX_ADC1_Init();
  /* USER CODE BEGIN 2 */
  ELRS_Init();
  ELRS_Knob_Switch_Init();
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);

  // ADC DMA只需启动一次，adc_buf[0..3]会由DMA持续刷新
  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_buf, 4) != HAL_OK)
  {
      Error_Handler();
  }
  __HAL_DMA_DISABLE_IT(&hdma_adc1, DMA_IT_HT);
  __HAL_DMA_DISABLE_IT(&hdma_adc1, DMA_IT_TC);
  HAL_Delay(2);
  for (uint8_t i = 0; i < 4; i++)
  {
      adc_filtered[i] = adc_buf[i];
  }

  /* USER CODE END 2 */
  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
    while (1)
    {
        ADC_Filter_Update();
        

        if (elrs_data.Switch == 1)
        {
            // 模式变化时复位飞行PID，避免从立翅/平翅切入飞行时带入旧状态
            if (last_mode != elrs_data.Mode)
            {
                Fly_PID_Reset_All();
                Fly_Center_Reset_All();
                last_mode = elrs_data.Mode;
                last_fly_zone = global_target_zone;

                // 模式切入时必须重置余弦状态机；否则会沿用上一次的相位或从0ms追赶到当前tick。
                if (elrs_data.Mode == 2)
                {
                    pose_initialized = 0;
                    EP_Reset(HAL_GetTick());
                }
                else
                {
                    fly_phase_start_tick = 0;
                    fly_cos_next_tick = 0;
                    fly_cos_idx = 0;
                    fly_cos_dir = 1;
                    ep_stroke_start_tick = 0;
                    Pose_Mode_Reset_To_Current();
                }
            }

            if (elrs_data.Mode == 2)
            {
                // 飞行/扑翼模式：只在这里使用PID，并使用遥控Yaw微调左右行程实现转弯
                Fly_Mode_PID_Control();
            }
            else if (elrs_data.Mode == 1)
            {
                // 立翅/中位模式：保持原逻辑，不启用PID
                Pose_Mode_Control(2230, 2150, 1875, 2030);
            }
            else
            {
                // 平翅/收姿态模式：保持原逻辑，不启用PID
                Pose_Mode_Control(1000,1000,800,940);
            }

            for (uint8_t i = 0; i < 4; i++)
            {
                Motor_Set_Output(i, dir[i], pwm_now[i]);
            }
        }
        else
        {
            Motor_Stop_All();
            Fly_PID_Reset_All();
            Fly_Center_Reset_All();
            last_mode = 0xFF;
            fly_phase_start_tick = 0;
            fly_cos_next_tick = 0;
            fly_cos_idx = 0;
            fly_cos_dir = 1;
            ep_stroke_start_tick = 0;
            pose_initialized = 0;
            pose_last_tick = 0;
        }
    }
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSIDiv = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)  //���ڽ����жϻص�����
{
	if(huart == &huart1)   //�жϴ���1�ж�	
	{
		ELRS_UARTE_RxCallback(Size);

	}
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
