#include "gimbal.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"
#include "bmi088.h"

// pitch目标角度限位(度): 编码器小值对应仰视(目标角为负),大值对应俯视(目标角为正)
#define PITCH_UP_LIMIT_ANGLE ((float)(PITCH_ECD_UP_LIMIT - PITCH_HORIZON_ECD) * ECD_ANGLE_COEF_DJI)
#define PITCH_DOWN_LIMIT_ANGLE ((float)(PITCH_ECD_DOWN_LIMIT - PITCH_HORIZON_ECD) * ECD_ANGLE_COEF_DJI)

static attitude_t *gimba_IMU_data; // 云台IMU数据
static DJIMotorInstance *yaw_motor, *pitch_motor;

static Publisher_t *gimbal_pub;                   // 云台应用消息发布者(云台反馈给cmd)
static Subscriber_t *gimbal_sub;                  // cmd控制消息订阅者
static Gimbal_Upload_Data_s gimbal_feedback_data; // 回传给cmd的云台状态信息
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;         // 来自cmd的控制信息

/*
 * 供调试器/Embedded Probe 在线整定的云台PID参数。
 * 这些变量放在普通RAM变量中, GimbalTask每周期把它们同步到电机PID对象。
 * 注意: 这里只修改运行时的值, 复位后会重新从GimbalInit中的配置加载默认值。
 */
volatile float gimbal_pid_yaw_angle_kp;
volatile float gimbal_pid_yaw_angle_ki;
volatile float gimbal_pid_yaw_angle_kd;
volatile float gimbal_pid_yaw_angle_max_out;
volatile float gimbal_pid_yaw_angle_deadband;
volatile float gimbal_pid_yaw_angle_integral_limit;
volatile float gimbal_pid_yaw_speed_kp;
volatile float gimbal_pid_yaw_speed_ki;
volatile float gimbal_pid_yaw_speed_kd;
volatile float gimbal_pid_yaw_speed_max_out;
volatile float gimbal_pid_yaw_speed_integral_limit;

volatile float gimbal_pid_pitch_angle_kp;
volatile float gimbal_pid_pitch_angle_ki;
volatile float gimbal_pid_pitch_angle_kd;
volatile float gimbal_pid_pitch_angle_max_out;
volatile float gimbal_pid_pitch_angle_deadband;
volatile float gimbal_pid_pitch_angle_integral_limit;
volatile float gimbal_pid_pitch_speed_kp;
volatile float gimbal_pid_pitch_speed_ki;
volatile float gimbal_pid_pitch_speed_kd;
volatile float gimbal_pid_pitch_speed_max_out;
volatile float gimbal_pid_pitch_speed_integral_limit;

// 向该变量写1可清除四个PID环的积分和输出历史(用于改Ki后重新开始)
volatile uint8_t gimbal_pid_clear_integrals;

static void GimbalPIDTuneLoad(void);
static void GimbalPIDTuneApply(void);
static void GimbalPIDClearIntegrals(void);

// static BMI088Instance *bmi088; // 云台IMU
void GimbalInit()
{   
    gimba_IMU_data = INS_Init(); // IMU先初始化,获取姿态数据指针赋给yaw电机的其他数据来源
    // YAW
    Motor_Init_Config_s yaw_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 1,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 3.9, // 8  //4.5
                .Ki = 0,
                .Kd = 0,
                .DeadBand = 0.1,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 100,

                .MaxOut = 500,
            },
            .speed_PID = {
                .Kp = 1208,  // 50 //70
                .Ki = 0,   // 200
                .Kd = 0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 3000,
                .MaxOut = 20000,
            },
            .other_angle_feedback_ptr = &gimba_IMU_data->YawTotalAngle,
            // 还需要增加角速度额外反馈指针,注意方向,ins_task.md中有c板的bodyframe坐标系说明
            .other_speed_feedback_ptr = &gimba_IMU_data->Gyro[2],
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .motor_type = GM6020};
    // PITCH
    Motor_Init_Config_s pitch_config = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = 2,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 10, // 10
                .Ki = 0,
                .Kd = 0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 100,
                .MaxOut = 500,
            },
            .speed_PID = {
                .Kp = 50,  // 50
                .Ki = 350, // 350
                .Kd = 0,   // 0
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 2500,
                .MaxOut = 20000,
            },
            .other_angle_feedback_ptr = &gimba_IMU_data->Pitch,
            // 与Qust相同的IMU安装方向: pitch角速度在机体y轴
            .other_speed_feedback_ptr = (&gimba_IMU_data->Gyro[1]),
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .motor_type = GM6020,
    };
    // 电机对total_angle闭环,上电时为零,会保持静止,收到遥控器数据再动
    yaw_motor = DJIMotorInit(&yaw_config);
    pitch_motor = DJIMotorInit(&pitch_config);

    GimbalPIDTuneLoad(); // 用当前配置值初始化在线整定变量

    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
}

/**
 * @brief 用当前电机PID配置初始化在线整定变量
 */
static void GimbalPIDTuneLoad(void)
{
    PIDInstance *yaw_angle = &yaw_motor->motor_controller.angle_PID;
    PIDInstance *yaw_speed = &yaw_motor->motor_controller.speed_PID;
    PIDInstance *pitch_angle = &pitch_motor->motor_controller.angle_PID;
    PIDInstance *pitch_speed = &pitch_motor->motor_controller.speed_PID;

    gimbal_pid_yaw_angle_kp = yaw_angle->Kp;
    gimbal_pid_yaw_angle_ki = yaw_angle->Ki;
    gimbal_pid_yaw_angle_kd = yaw_angle->Kd;
    gimbal_pid_yaw_angle_max_out = yaw_angle->MaxOut;
    gimbal_pid_yaw_angle_deadband = yaw_angle->DeadBand;
    gimbal_pid_yaw_angle_integral_limit = yaw_angle->IntegralLimit;
    gimbal_pid_yaw_speed_kp = yaw_speed->Kp;
    gimbal_pid_yaw_speed_ki = yaw_speed->Ki;
    gimbal_pid_yaw_speed_kd = yaw_speed->Kd;
    gimbal_pid_yaw_speed_max_out = yaw_speed->MaxOut;
    gimbal_pid_yaw_speed_integral_limit = yaw_speed->IntegralLimit;

    gimbal_pid_pitch_angle_kp = pitch_angle->Kp;
    gimbal_pid_pitch_angle_ki = pitch_angle->Ki;
    gimbal_pid_pitch_angle_kd = pitch_angle->Kd;
    gimbal_pid_pitch_angle_max_out = pitch_angle->MaxOut;
    gimbal_pid_pitch_angle_deadband = pitch_angle->DeadBand;
    gimbal_pid_pitch_angle_integral_limit = pitch_angle->IntegralLimit;
    gimbal_pid_pitch_speed_kp = pitch_speed->Kp;
    gimbal_pid_pitch_speed_ki = pitch_speed->Ki;
    gimbal_pid_pitch_speed_kd = pitch_speed->Kd;
    gimbal_pid_pitch_speed_max_out = pitch_speed->MaxOut;
    gimbal_pid_pitch_speed_integral_limit = pitch_speed->IntegralLimit;
}

/**
 * @brief 把在线整定变量同步到四个PID对象
 */
static void GimbalPIDTuneApply(void)
{
    PIDInstance *yaw_angle = &yaw_motor->motor_controller.angle_PID;
    PIDInstance *yaw_speed = &yaw_motor->motor_controller.speed_PID;
    PIDInstance *pitch_angle = &pitch_motor->motor_controller.angle_PID;
    PIDInstance *pitch_speed = &pitch_motor->motor_controller.speed_PID;

    yaw_angle->Kp = gimbal_pid_yaw_angle_kp;
    yaw_angle->Ki = gimbal_pid_yaw_angle_ki;
    yaw_angle->Kd = gimbal_pid_yaw_angle_kd;
    yaw_angle->MaxOut = gimbal_pid_yaw_angle_max_out;
    yaw_angle->DeadBand = gimbal_pid_yaw_angle_deadband;
    yaw_angle->IntegralLimit = gimbal_pid_yaw_angle_integral_limit;
    yaw_speed->Kp = gimbal_pid_yaw_speed_kp;
    yaw_speed->Ki = gimbal_pid_yaw_speed_ki;
    yaw_speed->Kd = gimbal_pid_yaw_speed_kd;
    yaw_speed->MaxOut = gimbal_pid_yaw_speed_max_out;
    yaw_speed->IntegralLimit = gimbal_pid_yaw_speed_integral_limit;

    pitch_angle->Kp = gimbal_pid_pitch_angle_kp;
    pitch_angle->Ki = gimbal_pid_pitch_angle_ki;
    pitch_angle->Kd = gimbal_pid_pitch_angle_kd;
    pitch_angle->MaxOut = gimbal_pid_pitch_angle_max_out;
    pitch_angle->DeadBand = gimbal_pid_pitch_angle_deadband;
    pitch_angle->IntegralLimit = gimbal_pid_pitch_angle_integral_limit;
    pitch_speed->Kp = gimbal_pid_pitch_speed_kp;
    pitch_speed->Ki = gimbal_pid_pitch_speed_ki;
    pitch_speed->Kd = gimbal_pid_pitch_speed_kd;
    pitch_speed->MaxOut = gimbal_pid_pitch_speed_max_out;
    pitch_speed->IntegralLimit = gimbal_pid_pitch_speed_integral_limit;
}

/**
 * @brief 清除四个PID环的积分和输出历史
 */
static void GimbalPIDClearIntegrals(void)
{
    PIDClear(&yaw_motor->motor_controller.angle_PID);
    PIDClear(&yaw_motor->motor_controller.speed_PID);
    PIDClear(&pitch_motor->motor_controller.angle_PID);
    PIDClear(&pitch_motor->motor_controller.speed_PID);
}

/**
 * @brief 限制pitch目标角, 防止指令超出编码器标定的上下限
 */
static float GimbalPitchLimit(float pitch_target)
{
    if (pitch_target < PITCH_UP_LIMIT_ANGLE)
        pitch_target = PITCH_UP_LIMIT_ANGLE;
    else if (pitch_target > PITCH_DOWN_LIMIT_ANGLE)
        pitch_target = PITCH_DOWN_LIMIT_ANGLE;
    return pitch_target;
}

/* 机器人云台控制核心任务,后续考虑只保留IMU控制,不再需要电机的反馈 */
void GimbalTask()
{
    // 获取云台控制数据
    // 后续增加未收到数据的处理
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);

    // 同步调试器/Embedded Probe写入的PID参数
    GimbalPIDTuneApply();
    if (gimbal_pid_clear_integrals)
    {
        GimbalPIDClearIntegrals();
        gimbal_pid_clear_integrals = 0;
    }

    float pitch_ref = GimbalPitchLimit(gimbal_cmd_recv.pitch);

    // @todo:现在已不再需要电机反馈,实际上可以始终使用IMU的姿态数据来作为云台的反馈,yaw电机的offset只是用来跟随底盘
    // 根据控制模式进行电机反馈切换和过渡,视觉模式在robot_cmd模块就已经设置好,gimbal只看yaw_ref和pitch_ref
    switch (gimbal_cmd_recv.gimbal_mode)
    {
    // 停止
    case GIMBAL_ZERO_FORCE:
        DJIMotorStop(yaw_motor);
        DJIMotorStop(pitch_motor);
        break;
    // 使用陀螺仪的反馈,底盘根据yaw电机的offset跟随云台或视觉模式采用
    case GIMBAL_GYRO_MODE: // 后续只保留此模式
        DJIMotorEnable(yaw_motor);
        DJIMotorEnable(pitch_motor);
        DJIMotorChangeFeed(yaw_motor, ANGLE_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(pitch_motor, ANGLE_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(pitch_motor, SPEED_LOOP, OTHER_FEED);
        DJIMotorSetRef(yaw_motor, gimbal_cmd_recv.yaw); // yaw和pitch会在robot_cmd中处理好多圈和单圈
        DJIMotorSetRef(pitch_motor, pitch_ref);
        break;
    // 云台自由模式,使用编码器反馈,底盘和云台分离,仅云台旋转,一般用于调整云台姿态(英雄吊射等)/能量机关
    case GIMBAL_FREE_MODE: // 后续删除,或加入云台追地盘的跟随模式(响应速度更快)
        DJIMotorEnable(yaw_motor);
        DJIMotorEnable(pitch_motor);
        DJIMotorChangeFeed(yaw_motor, ANGLE_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(pitch_motor, ANGLE_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(pitch_motor, SPEED_LOOP, OTHER_FEED);
        DJIMotorSetRef(yaw_motor, gimbal_cmd_recv.yaw); // yaw和pitch会在robot_cmd中处理好多圈和单圈
        DJIMotorSetRef(pitch_motor, pitch_ref);
        break;
    default:
        break;
    }

    // 在合适的地方添加pitch重力补偿前馈力矩
    // 根据IMU姿态/pitch电机角度反馈计算出当前配重下的重力矩
    // ...

    // 设置反馈数据,主要是imu和yaw的ecd
    gimbal_feedback_data.gimbal_imu_data = *gimba_IMU_data;
    gimbal_feedback_data.yaw_motor_single_round_angle = yaw_motor->measure.angle_single_round;

    // 推送消息
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);
}
