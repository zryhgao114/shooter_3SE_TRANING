#include "safety.h"

#include <string.h>

#include "FreeRTOS.h"
#include "task.h"
#include "system.h"
#include "DJI3508.h"
#include "DM4310.h"
#include "DM4310_pitch.h"


#define SAFETY_SHOOTER_DETAIL_MASK  (SAFETY_DETAIL_FRIC_STALL_L | SAFETY_DETAIL_FRIC_STALL_R |   \
                                     SAFETY_DETAIL_FRIC_STALL_U | SAFETY_DETAIL_DIAL_OVERSPEED | \
                                     SAFETY_DETAIL_FB_FRIC_L | SAFETY_DETAIL_FB_FRIC_R |         \
                                     SAFETY_DETAIL_FB_FRIC_U | SAFETY_DETAIL_FB_DIAL |           \
                                     SAFETY_DETAIL_CAN1_TX | SAFETY_DETAIL_CAN1_BUSOFF |         \
                                     SAFETY_DETAIL_CAN3_TX | SAFETY_DETAIL_CAN3_BUSOFF)
#define SAFETY_COMM_DETAIL_MASK     (SAFETY_DETAIL_FB_FRIC_L | SAFETY_DETAIL_FB_FRIC_R |         \
                                     SAFETY_DETAIL_FB_FRIC_U | SAFETY_DETAIL_FB_DIAL |           \
                                     SAFETY_DETAIL_FB_PITCH | SAFETY_DETAIL_CAN1_TX |            \
                                     SAFETY_DETAIL_CAN2_TX | SAFETY_DETAIL_CAN1_BUSOFF |         \
                                     SAFETY_DETAIL_CAN2_BUSOFF | SAFETY_DETAIL_CAN3_TX |         \
                                     SAFETY_DETAIL_CAN3_BUSOFF)

enum
{
    LINK_FRIC_L = 0,
    LINK_FRIC_R,
    LINK_FRIC_U,
    LINK_DIAL,
    LINK_PITCH,
    LINK_COUNT
};

typedef struct
{
    uint32_t   last_count;
    TickType_t last_change;
    bool       seen;        /* 上电后至少收到过一次反馈；从未出现的电机不算掉线 */
} SafetyLink_t;

static motor_t *const k_link_motor[LINK_COUNT] = {
    &DJI3508[0], &DJI3508[1], &DJI3508[2], &DM4310, &DM4310_Pitch
};
static const uint32_t k_link_fb_detail[LINK_COUNT] = {
    SAFETY_DETAIL_FB_FRIC_L, SAFETY_DETAIL_FB_FRIC_R, SAFETY_DETAIL_FB_FRIC_U,
    SAFETY_DETAIL_FB_DIAL, SAFETY_DETAIL_FB_PITCH
};
static const uint32_t k_link_bus[LINK_COUNT] = {
    SHOOTER_FRIC_CAN_INDEX, SHOOTER_FRIC_CAN_INDEX, SHOOTER_FRIC_CAN_INDEX,
    DIAL_CAN_INDEX, GIMBAL_PITCH_CAN_INDEX
};
static const uint32_t k_bus_tx_detail[SAFETY_CAN_BUS_COUNT] = {
    SAFETY_DETAIL_CAN1_TX, SAFETY_DETAIL_CAN2_TX, SAFETY_DETAIL_CAN3_TX
};
static const uint32_t k_bus_off_detail[SAFETY_CAN_BUS_COUNT] = {
    SAFETY_DETAIL_CAN1_BUSOFF, SAFETY_DETAIL_CAN2_BUSOFF, SAFETY_DETAIL_CAN3_BUSOFF
};
static const uint32_t k_fric_stall_detail[3] = {
    SAFETY_DETAIL_FRIC_STALL_L, SAFETY_DETAIL_FRIC_STALL_R, SAFETY_DETAIL_FRIC_STALL_U
};

static volatile uint32_t s_detail;
static volatile uint32_t s_latch_count;
static uint32_t     s_reset_count;
static uint32_t     s_reset_blockers;
static SafetyLink_t s_link[LINK_COUNT];
static bool         s_rc_seen;
static bool         s_rearm_required;

/* STOP + B 确认跟踪 */
static bool s_in_stop;
static bool s_b_released_in_stop;
static bool s_b_prev;

/* 由 CAN 发送侧（多个任务）写入，Safety_Update 读取 */
static volatile uint16_t s_queue_fail[SAFETY_CAN_BUS_COUNT];
static volatile uint16_t s_hw_fail[SAFETY_CAN_BUS_COUNT];
static volatile uint8_t  s_bus_off[SAFETY_CAN_BUS_COUNT];
static bool Safety_BusSeen(uint32_t bus);

void Safety_Init(void)
{
    taskENTER_CRITICAL();
    s_detail = 0U;
    s_latch_count = 0U;
    s_reset_count = 0U;
    s_reset_blockers = 0U;
    memset(s_link, 0, sizeof(s_link));
    s_rc_seen = false;
    s_rearm_required = false;
    s_in_stop = false;
    s_b_released_in_stop = false;
    s_b_prev = false;
    for (uint32_t i = 0U; i < SAFETY_CAN_BUS_COUNT; ++i)
    {
        s_queue_fail[i] = 0U;
        s_hw_fail[i] = 0U;
        s_bus_off[i] = 0U;
    }
    taskEXIT_CRITICAL();
}

void Safety_Latch(uint32_t detail)
{
    if (detail == 0U) return;

    taskENTER_CRITICAL();
    ++s_latch_count;
    s_detail |= detail;
    taskEXIT_CRITICAL();
}

static bool Safety_CountTx(volatile uint16_t *counter, bool ok)
{
    taskENTER_CRITICAL();
    if (ok)
    {
        *counter = 0U;
    }
    else if (*counter < 0xFFFFU)
    {
        ++(*counter);
    }
    const bool failed = (*counter >= SAFETY_CAN_TX_FAIL_LIMIT);
    taskEXIT_CRITICAL();
    return failed;
}

void Safety_ReportCanQueueTx(uint32_t bus, bool ok)
{
    if (bus >= SAFETY_CAN_BUS_COUNT) return;
    if (Safety_CountTx(&s_queue_fail[bus], ok) && Safety_BusSeen(bus))
    {
        Safety_Latch(k_bus_tx_detail[bus]);
    }
}

void Safety_ReportCanHwTx(uint32_t bus, bool ok)
{
    if (bus >= SAFETY_CAN_BUS_COUNT) return;
    if (Safety_CountTx(&s_hw_fail[bus], ok) && Safety_BusSeen(bus))
    {
        Safety_Latch(k_bus_tx_detail[bus]);
    }
}

void Safety_ReportCanBusOff(uint32_t bus, bool bus_off)
{
    if (bus >= SAFETY_CAN_BUS_COUNT) return;
    s_bus_off[bus] = bus_off ? 1U : 0U;
    if (bus_off && Safety_BusSeen(bus))
    {
        Safety_Latch(k_bus_off_detail[bus]);
    }
}

/* FrameCounter 被 FbAlive/Gymba_Run 的超时逻辑清 0 时不算“新反馈” */
static bool Safety_LinkFresh(SafetyLink_t *l, uint32_t count, TickType_t now)
{
    if (count == 0U)
    {
        l->last_count = 0U;
    }
    else if (count != l->last_count)
    {
        l->last_count = count;
        l->last_change = now;
        l->seen = true;
    }
    return l->seen &&
           ((TickType_t)(now - l->last_change) < pdMS_TO_TICKS(SAFETY_FB_TIMEOUT_MS));
}

static bool Safety_BusSeen(uint32_t bus)
{
    for (uint32_t i = 0U; i < LINK_COUNT; ++i)
    {
        if (k_link_bus[i] == bus && s_link[i].seen) return true;
    }
    return false;
}

static bool Safety_LinkIsFresh(uint32_t i, TickType_t now)
{
    return s_link[i].seen &&
           ((TickType_t)(now - s_link[i].last_change) < pdMS_TO_TICKS(SAFETY_FB_TIMEOUT_MS));
}

void Safety_Update(void)
{
    const TickType_t now = xTaskGetTickCount();

    for (uint32_t i = 0U; i < LINK_COUNT; ++i)
    {
        const bool was_seen = s_link[i].seen;
        const bool fresh = Safety_LinkFresh(&s_link[i], k_link_motor[i]->feedback.FrameCounter, now);
        if (was_seen && !fresh)
        {
            Safety_Latch(k_link_fb_detail[i]);
        }
    }

    for (uint32_t bus = 0U; bus < SAFETY_CAN_BUS_COUNT; ++bus)
    {
        /* 电机还没上电时没有 ACK，发送失败/bus-off 属于正常上电过程；总线建立过通信后才判故障 */
        const bool seen = Safety_BusSeen(bus);
        if (seen && s_bus_off[bus] != 0U)
        {
            Safety_Latch(k_bus_off_detail[bus]);
        }
        if (seen && ((s_queue_fail[bus] >= SAFETY_CAN_TX_FAIL_LIMIT) ||
                     (s_hw_fail[bus] >= SAFETY_CAN_TX_FAIL_LIMIT)))
        {
            Safety_Latch(k_bus_tx_detail[bus]);
        }
    }

    RC_Ctrl_t rc;
    Remote_Get(&rc);
    if (rc.online != 0U)
    {
        s_rc_seen = true;
    }
    else if (s_rc_seen)
    {
        Safety_Latch(SAFETY_DETAIL_REMOTE_LOST);
    }
}

bool Safety_IsLocked(void)
{
    return s_detail != 0U;
}

uint32_t Safety_GetFaultDetail(void)
{
    return s_detail;
}

uint32_t Safety_GetFaultCode(void)
{
    const uint32_t d = s_detail;
    uint32_t code = 0U;

    if ((d & SAFETY_DETAIL_FRIC_STALL_L) != 0U) code |= SAFETY_FAULT_FRIC_LEFT;
    if ((d & SAFETY_DETAIL_FRIC_STALL_R) != 0U) code |= SAFETY_FAULT_FRIC_RIGHT;
    if ((d & SAFETY_DETAIL_FRIC_STALL_U) != 0U) code |= SAFETY_FAULT_FRIC_UP;
    if ((d & SAFETY_DETAIL_DIAL_OVERSPEED) != 0U) code |= SAFETY_FAULT_DIAL;
    if ((d & (SAFETY_DETAIL_PITCH_OVERSPEED | SAFETY_DETAIL_PITCH_STALL |
              SAFETY_DETAIL_PITCH_RANGE)) != 0U) code |= SAFETY_FAULT_PITCH;
    if ((d & SAFETY_COMM_DETAIL_MASK) != 0U) code |= SAFETY_FAULT_CAN;
    if ((d & SAFETY_DETAIL_REMOTE_LOST) != 0U) code |= SAFETY_FAULT_REMOTE;
    return code;
}

bool Safety_ShooterStopRequired(void)
{
    return (s_detail & (SAFETY_SHOOTER_DETAIL_MASK | SAFETY_DOMAIN_VEHICLE_MASK)) != 0U;
}

bool Safety_VehicleStopRequired(void)
{
    return (s_detail & SAFETY_DOMAIN_VEHICLE_MASK) != 0U;
}

bool Safety_RearmRequired(void)
{
    return s_rearm_required;
}

uint32_t Safety_GetResetBlockers(void)
{
    return s_reset_blockers;
}

/* 故障复核：不论锁存了哪一位，当前任何故障条件仍在都拒绝复位 */
static uint32_t Safety_CollectBlockers(const RC_Ctrl_t *rc, TickType_t now)
{
    uint32_t b = 0U;

    if (rc->online == 0U) b |= SAFETY_DETAIL_REMOTE_LOST;

    for (uint32_t i = 0U; i < LINK_COUNT; ++i)
    {
        if (s_link[i].seen && !Safety_LinkIsFresh(i, now)) b |= k_link_fb_detail[i];
    }

    for (int i = 0; i < 3; ++i)
    {
        if (DJI3508_StallPending(i)) b |= k_fric_stall_detail[i];
    }
    if (DM4310_OverspeedPending()) b |= SAFETY_DETAIL_DIAL_OVERSPEED;
    if (DM4310_PitchOverspeedPending()) b |= SAFETY_DETAIL_PITCH_OVERSPEED;
    if (DM4310_PitchStallPending()) b |= SAFETY_DETAIL_PITCH_STALL;

    if (Safety_LinkIsFresh(LINK_PITCH, now))
    {
        if (DM4310_Pitch.error_id >= SAFETY_DM_ERR_FAULT_MIN) b |= SAFETY_DETAIL_DM_ERR_PITCH;
    }
    if (Safety_LinkIsFresh(LINK_DIAL, now) && DM4310.error_id >= SAFETY_DM_ERR_FAULT_MIN)
    {
        b |= SAFETY_DETAIL_DM_ERR_DIAL;
    }

    for (uint32_t bus = 0U; bus < SAFETY_CAN_BUS_COUNT; ++bus)
    {
        if (s_bus_off[bus] != 0U) b |= k_bus_off_detail[bus];
        if (s_queue_fail[bus] >= SAFETY_CAN_TX_FAIL_LIMIT ||
            s_hw_fail[bus] >= SAFETY_CAN_TX_FAIL_LIMIT)
        {
            b |= k_bus_tx_detail[bus];
        }
    }
    return b;
}

bool Safety_TryReset(const RC_Ctrl_t *rc)
{
    if (rc == NULL) return false;

    const bool online = (rc->online != 0U);
    const bool stop = online && (rc->rc.s1 == RC_SW_UP) && (rc->rc.s2 == RC_SW_UP);
    const bool b = online && ((rc->key & RC_KEY_B) != 0U);
    bool edge = false;

    if (!stop)
    {
        s_in_stop = false;
        s_b_released_in_stop = false;
    }
    else
    {
        if (!s_in_stop)
        {
            /* 刚进入 STOP：进入前按下/一直按住的 B 都不算，必须先在 STOP 里看到释放 */
            s_in_stop = true;
            s_b_released_in_stop = false;
        }
        if (!b)
        {
            s_b_released_in_stop = true;
        }
        else if (!s_b_prev && s_b_released_in_stop)
        {
            edge = true;
            s_b_released_in_stop = false;   /* 每次按下只尝试一次 */
        }
    }
    s_b_prev = b;

    if (s_rearm_required && rc->armed == 0U)
    {
        s_rearm_required = false;
    }

    if (!edge || !Safety_IsLocked())
    {
        return false;
    }

    const uint32_t latch_count = s_latch_count;
    const uint32_t blockers = Safety_CollectBlockers(rc, xTaskGetTickCount());
    s_reset_blockers = blockers;
    if (blockers != 0U)
    {
        return false;
    }

    taskENTER_CRITICAL();
    /* A higher-priority CAN task may report a new fault during the recheck. */
    if (s_latch_count != latch_count)
    {
        s_reset_blockers |= s_detail;
        taskEXIT_CRITICAL();
        return false;
    }
    s_rearm_required = (rc->armed != 0U);
    s_detail = 0U;
    taskEXIT_CRITICAL();
    for (int i = 0; i < 3; ++i) DJI3508[i].protect = 0U;
    DM4310.protect = 0U;
    DM4310_Pitch.protect = 0U;

    ++s_reset_count;
    return true;
}
