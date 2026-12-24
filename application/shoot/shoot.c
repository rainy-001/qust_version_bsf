#include "shoot.h"
#include "robot_def.h"

#include "dji_motor.h"
#include "message_center.h"
#include "bsp_dwt.h"
#include "general_def.h"
#include <math.h>

/* 对于双发射机构的机器人,将下面的数据封装成结构体即可,生成两份shoot应用实例 */
static DJIMotorInstance *friction_l, *friction_r, *loader; // 拨盘电机
// static servo_instance *lid; 需要增加弹舱盖

static Publisher_t *shoot_pub;
static Shoot_Ctrl_Cmd_s shoot_cmd_recv; // 来自cmd的发射控制信息
static Subscriber_t *shoot_sub;
static Shoot_Upload_Data_s shoot_feedback_data; // 来自cmd的发射控制信息

// 单发/三连发:只在进入该模式的那一拍累加一次目标角度,避免200Hz周期内反复累加导致飞车
static float single_target_angle = 0.0f;
static loader_mode_e last_load_mode = LOAD_STOP;

/* 拨盘卡弹检测与自动排卡参数。real_current 为 DJI 原始电流反馈量。 */
#define LOADER_JAM_CURRENT_THRESHOLD 6000
#define LOADER_JAM_SPEED_THRESHOLD 300.0f
#define LOADER_JAM_ANGLE_ERROR_THRESHOLD 80.0f
#define LOADER_JAM_DETECT_DELAY_MS 160.0f
#define LOADER_REVERSE_SPEED -3000.0f
#define LOADER_REVERSE_TIME_MS 180.0f
#define LOADER_MAX_JAM_RETRIES 3u
#define LOADER_HEALTHY_RESET_MS 500.0f

typedef enum
{
    LOADER_RECOVERY_NORMAL = 0,
    LOADER_RECOVERY_REVERSE,
    LOADER_RECOVERY_LATCHED,
} loader_recovery_state_e;

static loader_recovery_state_e loader_recovery_state = LOADER_RECOVERY_NORMAL;
static uint8_t loader_jam_detecting = 0;
static float loader_jam_start_ms = 0.0f;
static float loader_reverse_end_ms = 0.0f;
static uint8_t loader_jam_retry_count = 0;
static float loader_healthy_start_ms = 0.0f;

static uint8_t LoaderMotionRequested(loader_mode_e mode)
{
    return mode == LOAD_1_BULLET || mode == LOAD_3_BULLET || mode == LOAD_BURSTFIRE;
}

static uint8_t LoaderJamCondition(loader_mode_e mode)
{
    int32_t current = loader->measure.real_current;
    if (current < 0)
        current = -current;

    /* 有较大电流但转速接近零，才认为存在卡弹迹象。 */
    if (current < LOADER_JAM_CURRENT_THRESHOLD ||
        fabsf(loader->measure.speed_aps) >= LOADER_JAM_SPEED_THRESHOLD)
        return 0;

    /* 单发/三发到达目标角度后会保持位置，不能把保持电流误判为卡弹。 */
    if ((mode == LOAD_1_BULLET || mode == LOAD_3_BULLET) &&
        fabsf(single_target_angle - loader->measure.total_angle) <= LOADER_JAM_ANGLE_ERROR_THRESHOLD)
        return 0;

    return 1;
}

static void LoaderClearJamState(void)
{
    loader_recovery_state = LOADER_RECOVERY_NORMAL;
    loader_jam_detecting = 0;
    loader_jam_start_ms = 0.0f;
    loader_reverse_end_ms = 0.0f;
    loader_jam_retry_count = 0;
    loader_healthy_start_ms = 0.0f;
}

/*
 * 卡弹处理：检测到持续大电流且低速后，短暂反转，再恢复原来的发射模式。
 * 连续多次排卡失败后锁定拨盘，必须松开拨轮进入 LOAD_STOP 才能重新尝试。
 */
static void LoaderUpdateJamRecovery(float now_ms)
{
    if (shoot_cmd_recv.shoot_mode == SHOOT_OFF ||
        !LoaderMotionRequested(shoot_cmd_recv.load_mode))
    {
        LoaderClearJamState();
        return;
    }

    if (loader_recovery_state == LOADER_RECOVERY_REVERSE)
    {
        if (now_ms < loader_reverse_end_ms)
        {
            DJIMotorOuterLoop(loader, SPEED_LOOP);
            DJIMotorSetRef(loader, LOADER_REVERSE_SPEED);
            return;
        }

        loader_recovery_state = LOADER_RECOVERY_NORMAL;
        loader_jam_detecting = 0;
    }

    if (loader_recovery_state == LOADER_RECOVERY_LATCHED)
    {
        DJIMotorOuterLoop(loader, SPEED_LOOP);
        DJIMotorSetRef(loader, 0);
        return;
    }

    if (!LoaderJamCondition(shoot_cmd_recv.load_mode))
    {
        loader_jam_detecting = 0;
        if (fabsf(loader->measure.speed_aps) >= LOADER_JAM_SPEED_THRESHOLD)
        {
            if (loader_healthy_start_ms <= 0.0f)
                loader_healthy_start_ms = now_ms;
            else if (now_ms - loader_healthy_start_ms >= LOADER_HEALTHY_RESET_MS)
            {
                // 连续正常运行一段时间后，允许下一次卡弹重新从0次排卡开始计数。
                loader_jam_retry_count = 0;
                loader_healthy_start_ms = now_ms;
            }
        }
        else
        {
            loader_healthy_start_ms = 0.0f;
        }
        return;
    }

    loader_healthy_start_ms = 0.0f;

    if (!loader_jam_detecting)
    {
        loader_jam_detecting = 1;
        loader_jam_start_ms = now_ms;
        return;
    }

    if (now_ms - loader_jam_start_ms < LOADER_JAM_DETECT_DELAY_MS)
        return;

    loader_jam_detecting = 0;
    if (loader_jam_retry_count < LOADER_MAX_JAM_RETRIES)
    {
        loader_jam_retry_count++;
        loader_recovery_state = LOADER_RECOVERY_REVERSE;
        loader_reverse_end_ms = now_ms + LOADER_REVERSE_TIME_MS;
        DJIMotorOuterLoop(loader, SPEED_LOOP);
        DJIMotorSetRef(loader, LOADER_REVERSE_SPEED);
    }
    else
    {
        loader_recovery_state = LOADER_RECOVERY_LATCHED;
        DJIMotorOuterLoop(loader, SPEED_LOOP);
        DJIMotorSetRef(loader, 0);
    }
}

void ShootInit()
{
    // 左摩擦轮
    Motor_Init_Config_s friction_config = {
        .can_init_config = {
            .can_handle = &hcan1,
        },
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 20, // 20
                .Ki = 1, // 1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 10000,
                .MaxOut = 15000,
            },
            .current_PID = {
                .Kp = 0.7, // 0.7
                .Ki = 0.1, // 0.1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 10000,
                .MaxOut = 15000,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,

            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP | CURRENT_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_REVERSE,
        },
        .motor_type = M3508};
    friction_config.can_init_config.tx_id = 3,
    friction_l = DJIMotorInit(&friction_config);

    friction_config.can_init_config.tx_id = 4; // 右摩擦轮,改txid和方向就行
    friction_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    friction_r = DJIMotorInit(&friction_config);

    // 拨盘电机
    Motor_Init_Config_s loader_config = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = 5,
        },
        .controller_param_init_config = {
            .angle_PID = {
                // 角度环输出是"速度期望",MaxOut 限制单发时拨盘的最大转速(°/s)
                .Kp = 10, // 10
                .Ki = 0,
                .Kd = 0,
                .MaxOut = 3000,
            },
            .speed_PID = {
                .Kp = 10, // 10
                .Ki = 1, // 1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 5000,
                .MaxOut = 5000,
            },
            .current_PID = {
                .Kp = 0.7, // 0.7
                .Ki = 0.1, // 0.1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 5000,
                .MaxOut = 5000,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED, .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP, // 初始化成SPEED_LOOP,让拨盘停在原地,防止拨盘上电时乱转
            // 必须包含 ANGLE_LOOP,否则 DJIMotorOuterLoop(loader, ANGLE_LOOP) 时角度环不参与计算,
            // 单发目标角会被当成速度期望直接喂给速度环 → 拨盘疯转(比连发还快)
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP | CURRENT_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, // 注意方向设置为拨盘的拨出的击发方向
        },
        .motor_type = M2006 // 英雄使用m3508
    };
    loader = DJIMotorInit(&loader_config);

    shoot_pub = PubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
    shoot_sub = SubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
}

/* 机器人发射机构控制核心任务 */
void ShootTask()
{
    // 从cmd获取控制数据
    SubGetMessage(shoot_sub, &shoot_cmd_recv);

    // 对shoot mode等于SHOOT_STOP的情况特殊处理,直接停止所有电机(紧急停止)
    if (shoot_cmd_recv.shoot_mode == SHOOT_OFF)
    {
        DJIMotorStop(friction_l);
        DJIMotorStop(friction_r);
        DJIMotorStop(loader);
    }
    else // 恢复运行
    {
        DJIMotorEnable(friction_l);
        DJIMotorEnable(friction_r);
        DJIMotorEnable(loader);
    }

    // 模式切换的瞬间才重新计算单发/三连发的目标角度;保持同一模式时不重复累加
    if (shoot_cmd_recv.load_mode != last_load_mode)
    {
        if (shoot_cmd_recv.load_mode == LOAD_1_BULLET)
            single_target_angle = loader->measure.total_angle + ONE_BULLET_DELTA_ANGLE;
        else if (shoot_cmd_recv.load_mode == LOAD_3_BULLET)
            single_target_angle = loader->measure.total_angle + 3 * ONE_BULLET_DELTA_ANGLE;
        last_load_mode = shoot_cmd_recv.load_mode;
    }

    // 根据robotCMD传来的控制模式进行拨盘电机参考值设定和模式切换
    switch (shoot_cmd_recv.load_mode)
    {
    // 停止拨盘
    case LOAD_STOP:
        DJIMotorOuterLoop(loader, SPEED_LOOP); // 切换到速度环
        DJIMotorSetRef(loader, 0);             // 同时设定参考值为0,这样停止的速度最快
        break;
    // 单发模式:进入时目标角已算好,角度环走到目标后保持,直到模式切走
    case LOAD_1_BULLET:
        DJIMotorOuterLoop(loader, ANGLE_LOOP); // 切换到角度环
        DJIMotorSetRef(loader, single_target_angle);
        break;
    // 三连发,如果不需要后续可能删除
    case LOAD_3_BULLET:
        DJIMotorOuterLoop(loader, ANGLE_LOOP);
        DJIMotorSetRef(loader, single_target_angle);
        break;
    // 连发模式,对速度闭环,射频后续修改为可变,目前固定为1Hz
    case LOAD_BURSTFIRE:
        DJIMotorOuterLoop(loader, SPEED_LOOP);
        // 7齿拨盘：每发对应 ONE_BULLET_DELTA_ANGLE 度转子角度。
        DJIMotorSetRef(loader, shoot_cmd_recv.shoot_rate * ONE_BULLET_DELTA_ANGLE);
        // x颗/秒换算成速度,注意换算角速度(DJIMotor的速度单位是angle per second)
        break;
    // 拨盘反转,对速度闭环,后续增加卡弹检测(通过裁判系统剩余热量反馈和电机电流)
    // 也有可能需要从switch-case中独立出来
    case LOAD_REVERSE:
        DJIMotorOuterLoop(loader, SPEED_LOOP);
        DJIMotorSetRef(loader, LOADER_REVERSE_SPEED);
        break;
    default:
        while (1)
            ; // 未知模式,停止运行,检查指针越界,内存溢出等问题
    }

    /* 在正常参考值设置之后执行卡弹监测；排卡时会覆盖拨盘参考值。 */
    LoaderUpdateJamRecovery(DWT_GetTimeline_ms());
    shoot_feedback_data.loader_jammed = (loader_recovery_state == LOADER_RECOVERY_LATCHED);
    shoot_feedback_data.loader_recovering = (loader_recovery_state == LOADER_RECOVERY_REVERSE);
    shoot_feedback_data.loader_retry_count = loader_jam_retry_count;

    // 确定是否开启摩擦轮,后续可能修改为键鼠模式下始终开启摩擦轮(上场时建议一直开启)
    if (shoot_cmd_recv.friction_mode == FRICTION_ON)
    {
        // 根据收到的弹速设置设定摩擦轮电机参考值,需实测后填入
        switch (shoot_cmd_recv.bullet_speed)
        {
        case SMALL_AMU_15:
            DJIMotorSetRef(friction_l, 0);
            DJIMotorSetRef(friction_r, 0);
            break;
        case SMALL_AMU_18:
            DJIMotorSetRef(friction_l, 0);
            DJIMotorSetRef(friction_r, 0);
            break;
        case SMALL_AMU_30:
            DJIMotorSetRef(friction_l, 0);
            DJIMotorSetRef(friction_r, 0);
            break;
        default: // 当前为了调试设定的默认值4000,因为还没有加入裁判系统无法读取弹速.
            DJIMotorSetRef(friction_l, 30000);
            DJIMotorSetRef(friction_r, 30000);
            break;
        }
    }
    else // 关闭摩擦轮
    {
        DJIMotorSetRef(friction_l, 0);
        DJIMotorSetRef(friction_r, 0);
    }

    // 开关弹舱盖
    if (shoot_cmd_recv.lid_mode == LID_CLOSE)
    {
        //...
    }
    else if (shoot_cmd_recv.lid_mode == LID_OPEN)
    {
        //...
    }

    // 反馈数据,目前暂时没有要设定的反馈数据,后续可能增加应用离线监测以及卡弹反馈
    PubPushMessage(shoot_pub, (void *)&shoot_feedback_data);
}