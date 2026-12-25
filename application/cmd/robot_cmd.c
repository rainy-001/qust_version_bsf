// app
#include "robot_def.h"
#include "robot_cmd.h"
// module
#include "remote_control.h"
#include "ins_task.h"
#include "master_process.h"
#include "message_center.h"
#include "general_def.h"
#include "dji_motor.h"
#include "bmi088.h"
// bsp
#include "bsp_dwt.h"
#include "bsp_log.h"

// 私有宏,自动将编码器转换成角度值
#define YAW_ALIGN_ANGLE (YAW_CHASSIS_ALIGN_ECD * ECD_ANGLE_COEF_DJI) // 对齐时的角度,0-360
#define PTICH_HORIZON_ANGLE (PITCH_HORIZON_ECD * ECD_ANGLE_COEF_DJI) // pitch水平时电机的角度,0-360
// pitch目标角度限位(度): 编码器小值对应仰视(目标角为负),大值对应俯视(目标角为正)
#define PITCH_UP_LIMIT_ANGLE ((float)(PITCH_ECD_UP_LIMIT - PITCH_HORIZON_ECD) * ECD_ANGLE_COEF_DJI)
#define PITCH_DOWN_LIMIT_ANGLE ((float)(PITCH_ECD_DOWN_LIMIT - PITCH_HORIZON_ECD) * ECD_ANGLE_COEF_DJI)

/* cmd应用包含的模块实例指针和交互信息存储*/
#ifdef GIMBAL_BOARD // 对双板的兼容,条件编译
#include "can_comm.h"
static CANCommInstance *cmd_can_comm; // 双板通信
#endif
#ifdef ONE_BOARD
static Publisher_t *chassis_cmd_pub;   // 底盘控制消息发布者
static Subscriber_t *chassis_feed_sub; // 底盘反馈信息订阅者
#endif                                 // ONE_BOARD

static Chassis_Ctrl_Cmd_s chassis_cmd_send;      // 发送给底盘应用的信息,包括控制信息和UI绘制相关
static Chassis_Upload_Data_s chassis_fetch_data; // 从底盘应用接收的反馈信息信息,底盘功率枪口热量与底盘运动状态等

static RC_ctrl_t *rc_data;              // 遥控器数据,初始化时返回
static Vision_Recv_s *vision_recv_data; // 视觉接收数据指针,初始化时返回
// static Vision_Send_s vision_send_data;  // 视觉发送数据

static Publisher_t *gimbal_cmd_pub;            // 云台控制消息发布者
static Subscriber_t *gimbal_feed_sub;          // 云台反馈信息订阅者
static Gimbal_Ctrl_Cmd_s gimbal_cmd_send;      // 传递给云台的控制信息
static Gimbal_Upload_Data_s gimbal_fetch_data; // 从云台获取的反馈信息

static Publisher_t *shoot_cmd_pub;           // 发射控制消息发布者
static Subscriber_t *shoot_feed_sub;         // 发射反馈信息订阅者
static Shoot_Ctrl_Cmd_s shoot_cmd_send;      // 传递给发射的控制信息
static Shoot_Upload_Data_s shoot_fetch_data; // 从发射获取的反馈信息

static Robot_Status_e robot_state; // 机器人整体工作状态
static uint8_t fric_latched = 0;   // 摩擦轮开关锁存:向下拨过-400一次翻转一次
volatile uint32_t dbg_fric_toggles = 0; // 调试:翻转次数

BMI088Instance *bmi088_test; // 云台IMU
BMI088_Data_t bmi088_data;
void RobotCMDInit()
{
    // BMI088_Init_Config_s bmi088_config = {
    //     .cali_mode = BMI088_CALIBRATE_ONLINE_MODE,
    //     .work_mode = BMI088_BLOCK_TRIGGER_MODE,
    //     .spi_acc_config = {
    //         .spi_handle = &hspi1,
    //         .GPIOx = GPIOA,
    //         .cs_pin = GPIO_PIN_4,
    //         .spi_work_mode = SPI_DMA_MODE,
    //     },
    //     .acc_int_config = {
    //         .GPIOx = GPIOC,
    //         .GPIO_Pin = GPIO_PIN_4,
    //         .exti_mode = GPIO_EXTI_MODE_RISING,
    //     },
    //     .spi_gyro_config = {
    //         .spi_handle = &hspi1,
    //         .GPIOx = GPIOB,
    //         .cs_pin = GPIO_PIN_0,
    //         .spi_work_mode = SPI_DMA_MODE,
    //     },
    //     .gyro_int_config = {
    //         .GPIO_Pin = GPIO_PIN_5,
    //         .GPIOx = GPIOC,
    //         .exti_mode = GPIO_EXTI_MODE_RISING,
    //     },
    //     .heat_pwm_config = {
    //         .htim = &htim10,
    //         .channel = TIM_CHANNEL_1,
    //         .period = 1,
    //     },
    //     .heat_pid_config = {
    //         .Kp = 0.5,
    //         .Ki = 0,
    //         .Kd = 0,
    //         .DeadBand = 0.1,
    //         .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
    //         .IntegralLimit = 100,
    //         .MaxOut = 100,
    //     },
    // };
    //bmi088_test = BMI088Register(&bmi088_config);
   rc_data = RemoteControlInit(&huart3);   // 修改为对应串口,注意如果是自研板dbus协议串口需选用添加了反相器的那个
    vision_recv_data = VisionInit(&huart1); // 视觉通信串口

    gimbal_cmd_pub = PubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    gimbal_feed_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    shoot_cmd_pub = PubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
    shoot_feed_sub = SubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));

#ifdef ONE_BOARD // 双板兼容
    chassis_cmd_pub = PubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_feed_sub = SubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = &hcan2,
            .tx_id = 0x312,
            .rx_id = 0x311,
        },
        .recv_data_len = sizeof(Chassis_Upload_Data_s),
        .send_data_len = sizeof(Chassis_Ctrl_Cmd_s),
    };
    cmd_can_comm = CANCommInit(&comm_conf);
#endif // GIMBAL_BOARD
    gimbal_cmd_send.pitch = 0;

    robot_state = ROBOT_READY; // 启动时机器人进入工作模式,后续加入所有应用初始化完成之后再进入
}

/**
 * @brief 根据gimbal app传回的当前电机角度计算和零位的误差
 *        单圈绝对角度的范围是0~360,说明文档中有图示
 *
 */
static void CalcOffsetAngle()
{
    // 别名angle提高可读性,不然太长了不好看,虽然基本不会动这个函数
    static float angle;
    angle = gimbal_fetch_data.yaw_motor_single_round_angle; // 从云台获取的当前yaw电机单圈角度
#if YAW_ECD_GREATER_THAN_4096                               // 如果大于180度
    if (angle > YAW_ALIGN_ANGLE && angle <= 180.0f + YAW_ALIGN_ANGLE)
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    else if (angle > 180.0f + YAW_ALIGN_ANGLE)
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE - 360.0f;
    else
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
#else // 小于180度
    if (angle > YAW_ALIGN_ANGLE)
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    else if (angle <= YAW_ALIGN_ANGLE && angle >= YAW_ALIGN_ANGLE - 180.0f)
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    else
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE + 360.0f;
#endif
}

/**
 * @brief 遥控器控制: 拨码开关模式、左右摇杆控制和拨轮发射控制
 *
 */
static void RemoteControlSet()
{
    robot_state = ROBOT_READY;

    // 右拨码开关: 上=小陀螺模式, 中=底盘跟随云台, 下=底盘不跟随
    if (switch_is_up(rc_data[TEMP].rc.switch_right))
        chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
    else if (switch_is_mid(rc_data[TEMP].rc.switch_right))
        chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
    else if (switch_is_down(rc_data[TEMP].rc.switch_right))
        chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
    else
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;

    // 云台使用IMU姿态反馈, 操作手模式和自瞄模式均为GYRO模式
    gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;

    // 右摇杆控制云台视角: 水平->yaw, 竖直->pitch
    // 方向与Qust验证过的摇杆方向一致(对应Qust的kYawSign/kPitchSign=-1)
    gimbal_cmd_send.yaw -= 0.005f * (float)rc_data[TEMP].rc.rocker_r_;
    gimbal_cmd_send.pitch -= 0.001f * (float)rc_data[TEMP].rc.rocker_r1;

    // 左摇杆控制底盘平移方向: 上下->前后(vx), 左右->平移(vy)
    chassis_cmd_send.vx = 10.0f * (float)rc_data[TEMP].rc.rocker_l1;
    chassis_cmd_send.vy = 10.0f * (float)rc_data[TEMP].rc.rocker_l_;

    // 非停机模式允许发射机构工作
    shoot_cmd_send.shoot_mode = SHOOT_ON;

    // 发射参数:拨轮只用上拨(正值),下端不再使用
    //   上拨到连发阈值(>=4500):刚进入打一发(单发);停留超过200ms转为连发;离开即停
    const int16_t dial = rc_data[TEMP].rc.dial;
    const float now_ms = DWT_GetTimeline_ms();

    // 摩擦轮开关:向下拨过 -400 一次翻转一次
    //   加了两道去抖:①必须先回到中位(|dial|<150)才允许下次触发 ②两次翻转至少间隔300ms
    //   否则拨轮回弹/数值跳变会被当成多次"向下拨",一次拨动就翻转了两次,摩擦轮看起来只转一下
    static uint8_t fric_armed = 1;
    static float fric_lock_ms = 0.0f;
    if (dial > -150 && dial < 150)
        fric_armed = 1;
    if (fric_armed && dial <= -400 && (now_ms - fric_lock_ms) > 300.0f)
    {
        fric_latched = !fric_latched;
        dbg_fric_toggles++;
        fric_armed = 0;
        fric_lock_ms = now_ms;
    }
    shoot_cmd_send.friction_mode = fric_latched ? FRICTION_ON : FRICTION_OFF;

    // 上拨到阈值(>=4500)后:进入瞬间打一发;停留<200ms就松开 → 这一发就是单发
    // 停留>=200ms → 切换为连发;离开该区间即停
    static uint8_t burst_region = 0;          // 是否处于连发阈值区间内
    static uint8_t single_fired = 0;          // 本次进入是否已经触发过单发
    static float region_since_ms = 0.0f;      // 进入区间的时间
    static float last_trigger_ms = -10000.0f; // 上次触发单发的时间(用于去抖)

    if (dial >= 4500)
    {
        // 必须"离开过区间"且距上次触发>300ms,才允许开始新的一次触发(防止拨轮抖动/回弹重复触发)
        if (!burst_region && (now_ms - last_trigger_ms) > 300.0f)
        {
            burst_region = 1;
            single_fired = 0;
            region_since_ms = now_ms;
        }

        if (burst_region)
        {
            if (!single_fired) // 进入瞬间:先打一发
            {
                shoot_cmd_send.load_mode = LOAD_1_BULLET;
                single_fired = 1;
                last_trigger_ms = now_ms;
            }
            else if ((now_ms - region_since_ms) >= 200.0f) // 停留超过0.2s:连发
                shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
            else
                shoot_cmd_send.load_mode = LOAD_1_BULLET;
        }
        else
        {
            shoot_cmd_send.load_mode = LOAD_STOP; // 去抖窗口内不重复触发
        }
    }
    else
    {
        burst_region = 0;
        // 单发触发后至少800ms内继续走角度环，给拨盘完成1851°转子角度留足时间
        if (single_fired && (now_ms - last_trigger_ms) < 800.0f)
            shoot_cmd_send.load_mode = LOAD_1_BULLET;
        else
        {
            shoot_cmd_send.load_mode = LOAD_STOP;
            single_fired = 0;
        }
    }

    // 射频控制,固定每秒1发,后续可以根据左侧拨轮的值大小切换射频,
    shoot_cmd_send.shoot_rate = 8;
}

/**
 * @brief 自瞄模式: 视觉有目标时直接使用视觉给出的云台目标角度
 *        当前 master_process 的视觉 flag_register 尚未解析, target_state 可能一直为 NO_TARGET;
 *        没有目标时保留操作手摇杆控制(RemoteControlSet已经处理)
 */
static void AutoAimSet()
{
    if (vision_recv_data->target_state != NO_TARGET)
    {
        gimbal_cmd_send.yaw = vision_recv_data->yaw;
        gimbal_cmd_send.pitch = vision_recv_data->pitch;
    }
}

/**
 * @brief 整车停机: 云台、底盘、发射机构全部停止
 */
static void StopRobotSet()
{
    robot_state = ROBOT_STOP;
    chassis_cmd_send.vx = 0.0f;
    chassis_cmd_send.vy = 0.0f;
    chassis_cmd_send.wz = 0.0f;
    chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
    gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
    shoot_cmd_send.shoot_mode = SHOOT_OFF;
    shoot_cmd_send.friction_mode = FRICTION_OFF;
    shoot_cmd_send.load_mode = LOAD_STOP;
    fric_latched = 0;
}

/* 机器人核心控制任务,200Hz频率运行(必须高于视觉发送频率) */
void RobotCMDTask()
{
   // BMI088Acquire(bmi088_test,&bmi088_data) ;
    // 从其他应用获取回传数据
#ifdef ONE_BOARD
    SubGetMessage(chassis_feed_sub, (void *)&chassis_fetch_data);
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    chassis_fetch_data = *(Chassis_Upload_Data_s *)CANCommGet(cmd_can_comm);
#endif // GIMBAL_BOARD
    SubGetMessage(shoot_feed_sub, &shoot_fetch_data);
    SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data);

    // 根据gimbal的反馈值计算云台和底盘正方向的夹角,不需要传参,通过static私有变量完成
    CalcOffsetAngle();

    // 左拨码开关: 上=自瞄模式, 中=操作手模式, 下=整车停机
    if (switch_is_up(rc_data[TEMP].rc.switch_left))
    {
        RemoteControlSet();
        AutoAimSet();
    }
    else if (switch_is_mid(rc_data[TEMP].rc.switch_left))
    {
        RemoteControlSet();
    }
    else
    {
        // 下拨停机; 开关值异常(如遥控器离线时数据全0)也停机
        StopRobotSet();
    }

    // pitch目标角度限位, 防止目标角不断累积到机械限位外
    if (gimbal_cmd_send.pitch < PITCH_UP_LIMIT_ANGLE)
        gimbal_cmd_send.pitch = PITCH_UP_LIMIT_ANGLE;
    else if (gimbal_cmd_send.pitch > PITCH_DOWN_LIMIT_ANGLE)
        gimbal_cmd_send.pitch = PITCH_DOWN_LIMIT_ANGLE;

    // 设置视觉发送数据,还需增加加速度和角速度数据
    // VisionSetFlag(chassis_fetch_data.enemy_color,,chassis_fetch_data.bullet_speed)

    // 推送消息,双板通信,视觉通信等
    // 其他应用所需的控制数据在RemoteControlSet()中完成设置
#ifdef ONE_BOARD
    PubPushMessage(chassis_cmd_pub, (void *)&chassis_cmd_send);
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    CANCommSend(cmd_can_comm, (void *)&chassis_cmd_send);
#endif // GIMBAL_BOARD
    PubPushMessage(shoot_cmd_pub, (void *)&shoot_cmd_send);
    PubPushMessage(gimbal_cmd_pub, (void *)&gimbal_cmd_send);
}
