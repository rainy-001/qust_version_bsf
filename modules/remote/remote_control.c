#include "remote_control.h"
#include "string.h"
#include "bsp_usart.h"
#include "memory.h"
#include "stdlib.h"
#include "daemon.h"
#include "bsp_log.h"

#define REMOTE_CONTROL_FRAME_SIZE 18u // 遥控器接收的buffer大小
#define SBUS_FRAME_SIZE 25u//fs遥控器的buffer

//新遥控器摇杆位置
#define SWITCH_HIGH 1807
#define SWITCH_MID  1024
#define SWITCH_LOW  240
#define SWITCH_TOLERANCE 200

// 遥控器数据
static RC_ctrl_t rc_ctrl[2];     //[0]:当前数据TEMP,[1]:上一次的数据LAST.用于按键持续按下和切换的判断
static FS_RC_ctrl_t fs_rc_ctrl[2]; //[0]:当前数据TEMP,[1]:上一次的数据LAST.用于按键持续按下和切换的判断
static uint8_t rc_init_flag = 0; // 遥控器初始化标志位

/* 调试用:拨轮行程历史极值(排查行程/方向用,确认后可删) */
volatile int16_t dbg_dial_min = 0;
volatile int16_t dbg_dial_max = 0;
volatile uint16_t dbg_wheel_raw_min = 0xFFFF; // 字节16~17的原始16位值
volatile uint16_t dbg_wheel_raw_max = 0;
volatile uint16_t dbg_wheel_raw_last = 0;     // 最近一帧的原始16位值(判断静止时的中心值)
volatile uint32_t dbg_frame_reject = 0;       // 被整帧丢弃的帧数(帧错位/噪声)
/* 调试用:18字节逐字节的历史极值,用于找出"拨轮到底在哪个字段" */
volatile uint8_t dbg_byte_min[18];
volatile uint8_t dbg_byte_max[18];
static uint8_t dbg_byte_init_done = 0;

// 遥控器拥有的串口实例,因为遥控器是单例,所以这里只有一个,就不封装了
static USARTInstance *rc_usart_instance;
static DaemonInstance *rc_daemon_instance;

/**
 * @brief 矫正遥控器摇杆的值:摇杆超过±660视为坏帧,置0;拨轮在机械极限常轻微越界,做限幅
 *
 */
static void RectifyRCjoystick()
{
    // 4个摇杆:越界视为无效值,置0(接收机掉线时DMA缓冲区全0,减1024后是-1024,必须清零)
    for (uint8_t i = 0; i < 4; ++i)
        if (abs(*(&rc_ctrl[TEMP].rc.rocker_l_ + i)) > 660)
            *(&rc_ctrl[TEMP].rc.rocker_l_ + i) = 0;

    // 拨轮字段的低11位已由解析时截断,这里不再做额外的越界处理
    // (接收机会在字节17的高位塞入标志,不能让这些标志影响拨轮值)
}

/**
 * @brief 遥控器数据解析
 *
 * @param sbus_buf 接收buffer
 */
static void sbus_to_rc(const uint8_t *sbus_buf)
{
    // 调试用:记录18字节的极值(在做帧校验之前,这样被丢弃的帧也能看到),用于定位拨轮字段
    if (!dbg_byte_init_done)
    {
        for (uint8_t i = 0; i < 18; ++i)
        {
            dbg_byte_min[i] = 0xFF;
            dbg_byte_max[i] = 0;
        }
        dbg_byte_init_done = 1;
    }
    for (uint8_t i = 0; i < 18; ++i)
    {
        if (sbus_buf[i] < dbg_byte_min[i])
            dbg_byte_min[i] = sbus_buf[i];
        if (sbus_buf[i] > dbg_byte_max[i])
            dbg_byte_max[i] = sbus_buf[i];
    }

    // 先取出原始11位通道值,再做整帧有效性校验
    uint16_t ch0 = (uint16_t)((sbus_buf[0] | (sbus_buf[1] << 8)) & 0x07FF);                                         //!< Channel 0
    uint16_t ch1 = (uint16_t)(((sbus_buf[1] >> 3) | (sbus_buf[2] << 5)) & 0x07FF);                                  //!< Channel 1
    uint16_t ch2 = (uint16_t)(((sbus_buf[2] >> 6) | (sbus_buf[3] << 2) | (sbus_buf[4] << 10)) & 0x07FF);            //!< Channel 2
    uint16_t ch3 = (uint16_t)(((sbus_buf[4] >> 1) | (sbus_buf[5] << 7)) & 0x07FF);                                  //!< Channel 3
    uint16_t wheel_raw = (uint16_t)(sbus_buf[16] | (sbus_buf[17] << 8)); // 拨轮字段(手册标为保留字段,16bit)

    rc_ctrl[TEMP].rc.rocker_r_ = (int16_t)ch0 - RC_CH_VALUE_OFFSET;  //!< Channel 0
    rc_ctrl[TEMP].rc.rocker_r1 = (int16_t)ch1 - RC_CH_VALUE_OFFSET;  //!< Channel 1
    rc_ctrl[TEMP].rc.rocker_l_ = (int16_t)ch2 - RC_CH_VALUE_OFFSET;  //!< Channel 2
    rc_ctrl[TEMP].rc.rocker_l1 = (int16_t)ch3 - RC_CH_VALUE_OFFSET;  //!< Channel 3

    dbg_wheel_raw_last = wheel_raw;
    if (wheel_raw < dbg_wheel_raw_min)
        dbg_wheel_raw_min = wheel_raw;
    if (wheel_raw > dbg_wheel_raw_max)
        dbg_wheel_raw_max = wheel_raw;
    // 字节16~17是拨轮字段:实测是16位绝对量(中位1024,下端约1684,上端约6876,可多圈),不能只取低11位
    rc_ctrl[TEMP].rc.dial = (int16_t)((int32_t)wheel_raw - RC_CH_VALUE_OFFSET); // 左侧拨轮
    // 调试用:记录拨轮行程的历史极值(排查行程/方向用,确认后可删)
    if (rc_ctrl[TEMP].rc.dial < dbg_dial_min)
        dbg_dial_min = rc_ctrl[TEMP].rc.dial;
    if (rc_ctrl[TEMP].rc.dial > dbg_dial_max)
        dbg_dial_max = rc_ctrl[TEMP].rc.dial;
    RectifyRCjoystick();
    // 开关,0左1右
    rc_ctrl[TEMP].rc.switch_right = ((sbus_buf[5] >> 4) & 0x0003);     //!< Switch right
    rc_ctrl[TEMP].rc.switch_left = ((sbus_buf[5] >> 4) & 0x000C) >> 2; //!< Switch left

    // 鼠标解析
    rc_ctrl[TEMP].mouse.x = (sbus_buf[6] | (sbus_buf[7] << 8)); //!< Mouse X axis
    rc_ctrl[TEMP].mouse.y = (sbus_buf[8] | (sbus_buf[9] << 8)); //!< Mouse Y axis
    rc_ctrl[TEMP].mouse.press_l = sbus_buf[12];                 //!< Mouse Left Is Press ?
    rc_ctrl[TEMP].mouse.press_r = sbus_buf[13];                 //!< Mouse Right Is Press ?

    //  位域的按键值解算,直接memcpy即可,注意小端低字节在前,即lsb在第一位,msb在最后
    *(uint16_t *)&rc_ctrl[TEMP].key[KEY_PRESS] = (uint16_t)(sbus_buf[14] | (sbus_buf[15] << 8));
    if (rc_ctrl[TEMP].key[KEY_PRESS].ctrl) // ctrl键按下
        rc_ctrl[TEMP].key[KEY_PRESS_WITH_CTRL] = rc_ctrl[TEMP].key[KEY_PRESS];
    else
        memset(&rc_ctrl[TEMP].key[KEY_PRESS_WITH_CTRL], 0, sizeof(Key_t));
    if (rc_ctrl[TEMP].key[KEY_PRESS].shift) // shift键按下
        rc_ctrl[TEMP].key[KEY_PRESS_WITH_SHIFT] = rc_ctrl[TEMP].key[KEY_PRESS];
    else
        memset(&rc_ctrl[TEMP].key[KEY_PRESS_WITH_SHIFT], 0, sizeof(Key_t));

    uint16_t key_now = rc_ctrl[TEMP].key[KEY_PRESS].keys,                   // 当前按键是否按下
        key_last = rc_ctrl[LAST].key[KEY_PRESS].keys,                       // 上一次按键是否按下
        key_with_ctrl = rc_ctrl[TEMP].key[KEY_PRESS_WITH_CTRL].keys,        // 当前ctrl组合键是否按下
        key_with_shift = rc_ctrl[TEMP].key[KEY_PRESS_WITH_SHIFT].keys,      //  当前shift组合键是否按下
        key_last_with_ctrl = rc_ctrl[LAST].key[KEY_PRESS_WITH_CTRL].keys,   // 上一次ctrl组合键是否按下
        key_last_with_shift = rc_ctrl[LAST].key[KEY_PRESS_WITH_SHIFT].keys; // 上一次shift组合键是否按下

    for (uint16_t i = 0, j = 0x1; i < 16; j <<= 1, i++)
    {
        if (i == 4 || i == 5) // 4,5位为ctrl和shift,直接跳过
            continue;
        // 如果当前按键按下,上一次按键没有按下,且ctrl和shift组合键没有按下,则按键按下计数加1(检测到上升沿)
        if ((key_now & j) && !(key_last & j) && !(key_with_ctrl & j) && !(key_with_shift & j))
            rc_ctrl[TEMP].key_count[KEY_PRESS][i]++;
        // 当前ctrl组合键按下,上一次ctrl组合键没有按下,则ctrl组合键按下计数加1(检测到上升沿)
        if ((key_with_ctrl & j) && !(key_last_with_ctrl & j))
            rc_ctrl[TEMP].key_count[KEY_PRESS_WITH_CTRL][i]++;
        // 当前shift组合键按下,上一次shift组合键没有按下,则shift组合键按下计数加1(检测到上升沿)
        if ((key_with_shift & j) && !(key_last_with_shift & j))
            rc_ctrl[TEMP].key_count[KEY_PRESS_WITH_SHIFT][i]++;
    }

    memcpy(&rc_ctrl[LAST], &rc_ctrl[TEMP], sizeof(RC_ctrl_t)); // 保存上一次的数据,用于按键持续按下和切换的判断
}

/**
 * @brief 遥控器数据解析
 *
 * @param sbus_buf 接收buffer
 */
static void fs_to_rc(const uint8_t *sbus_buf)
{
   
    fs_rc_ctrl[TEMP].rc.rocker_r_ = ((sbus_buf[1]     | sbus_buf[2] << 8) & 0x07FF)-1024u;
    fs_rc_ctrl[TEMP].rc.rocker_r1 = ((sbus_buf[2] >> 3 | sbus_buf[3] << 5) & 0x07FF) -1024u;
    fs_rc_ctrl[TEMP].rc.rocker_l1 = ((sbus_buf[3] >> 6 | sbus_buf[4] << 2 | sbus_buf[5] << 10) & 0x07FF) - 1024u;
    fs_rc_ctrl[TEMP].rc.rocker_l_ = ((sbus_buf[5] >> 1 | sbus_buf[6] << 7) & 0x07FF) - 1024u;

    for (uint8_t i = 0; i < 4; ++i)
        if (*(&fs_rc_ctrl[TEMP].rc.rocker_l_ + i) > 660){
             *(&fs_rc_ctrl[TEMP].rc.rocker_l_ + i) = 660;
        }else if(*(&fs_rc_ctrl[TEMP].rc.rocker_l_ + i) < -660){
            *(&fs_rc_ctrl[TEMP].rc.rocker_l_ + i) = -660;
        }
           
    //旋钮
    fs_rc_ctrl[TEMP].rc.knob_l = ((sbus_buf[6] >> 4 | sbus_buf[7] << 4) & 0x07FF)-240u;
    fs_rc_ctrl[TEMP].rc.knob_r = ((sbus_buf[7] >> 7 | sbus_buf[8] << 1 | sbus_buf[9] << 9) & 0x07FF)-240u;
    //拨杆0上，1中，2下
    fs_rc_ctrl[TEMP].channel[6] = ((sbus_buf[9] >> 2 | sbus_buf[10] << 6) & 0x07FF);
    fs_rc_ctrl[TEMP].channel[7] = ((sbus_buf[10] >> 5 | sbus_buf[11] << 3) & 0x07FF);
    fs_rc_ctrl[TEMP].channel[8] = ((sbus_buf[12] | sbus_buf[13] << 8 ) & 0x07FF);
    fs_rc_ctrl[TEMP].channel[9] = ((sbus_buf[13] >> 3 | sbus_buf[14] << 5) & 0x07FF);
    for (int i = 6; i <= 9; i++) 
    {
        uint16_t val = fs_rc_ctrl[TEMP].channel[i];
        if (val > SWITCH_HIGH - SWITCH_TOLERANCE && val < SWITCH_HIGH + SWITCH_TOLERANCE)
        {
            fs_rc_ctrl[TEMP].channel[i] = 2; // 下挡
        }
        else if (val > SWITCH_MID - SWITCH_TOLERANCE && val < SWITCH_MID + SWITCH_TOLERANCE)
        {
            fs_rc_ctrl[TEMP].channel[i] = 1; // 中挡
        }
        else if (val > SWITCH_LOW - SWITCH_TOLERANCE && val < SWITCH_LOW + SWITCH_TOLERANCE)
        {
            fs_rc_ctrl[TEMP].channel[i] = 0; // 上挡
        }
        else
        {
            fs_rc_ctrl[TEMP].channel[i] = 1; // 默认归中
        }
    }

    fs_rc_ctrl[TEMP].rc.switch_left_1 = fs_rc_ctrl[TEMP].channel[6];
    fs_rc_ctrl[TEMP].rc.switch_left_2 = fs_rc_ctrl[TEMP].channel[7];
    fs_rc_ctrl[TEMP].rc.switch_right_1 = fs_rc_ctrl[TEMP].channel[8];
    fs_rc_ctrl[TEMP].rc.switch_right_2 = fs_rc_ctrl[TEMP].channel[9];

    memcpy(&fs_rc_ctrl[LAST], &fs_rc_ctrl[TEMP], sizeof(FS_RC_ctrl_t)); // 保存上一次的数据,用于按键持续按下和切换的判断

}

/**
 * @brief 对sbus_to_rc的简单封装,用于注册到bsp_usart的回调函数中
 *
 */
static void RemoteControlRxCallback()
{
    DaemonReload(rc_daemon_instance); // 先喂狗
    // 帧长不对(丢字节/噪声)直接丢弃,否则半帧会被当成完整帧解析出错误的拨轮/摇杆值
    if (rc_usart_instance->last_recv_size != REMOTE_CONTROL_FRAME_SIZE)
        return;
    sbus_to_rc(rc_usart_instance->recv_buff); // 进行协议解析
}

/**
 * @brief 对fs_to_rc的简单封装,用于注册到bsp_usart的回调函数中
 *
 */
static void FS_RemoteControlRxCallback()
{
    DaemonReload(rc_daemon_instance); // 先喂狗
    if (rc_usart_instance->last_recv_size != SBUS_FRAME_SIZE)
        return;
    fs_to_rc(rc_usart_instance->recv_buff); // 进行协议解析
}

/**
 * @brief 遥控器离线的回调函数,注册到守护进程中,串口掉线时调用
 *
 */
static void RCLostCallback(void *id)
{
    memset(rc_ctrl, 0, sizeof(rc_ctrl)); // 清空遥控器数据
    USARTServiceInit(rc_usart_instance); // 尝试重新启动接收
    LOGWARNING("[rc] remote control lost");
}

static void FS_RCLostCallback(void *id)
{
    memset(fs_rc_ctrl, 0, sizeof(fs_rc_ctrl)); // 清空遥控器数据
    USARTServiceInit(rc_usart_instance); // 尝试重新启动接收
    LOGWARNING("[rc] remote control lost");
}

RC_ctrl_t *RemoteControlInit(UART_HandleTypeDef *rc_usart_handle)
{
    USART_Init_Config_s conf;
    conf.module_callback = RemoteControlRxCallback;
    conf.usart_handle = rc_usart_handle;
    conf.recv_buff_size = REMOTE_CONTROL_FRAME_SIZE;
    rc_usart_instance = USARTRegister(&conf);

    // 进行守护进程的注册,用于定时检查遥控器是否正常工作
    Daemon_Init_Config_s daemon_conf = {
        .reload_count = 10, // 100ms未收到数据视为离线,遥控器的接收频率实际上是1000/14Hz(大约70Hz)
        .callback = RCLostCallback,
        .owner_id = NULL, // 只有1个遥控器,不需要owner_id
    };
    rc_daemon_instance = DaemonRegister(&daemon_conf);

    rc_init_flag = 1;
    return rc_ctrl;
}

FS_RC_ctrl_t *FS_RemoteControlInit(UART_HandleTypeDef *rc_usart_handle)
{
    USART_Init_Config_s conf;
    conf.module_callback = FS_RemoteControlRxCallback;
    conf.usart_handle = rc_usart_handle;
    conf.recv_buff_size = SBUS_FRAME_SIZE;
    rc_usart_instance = USARTRegister(&conf);

    // 进行守护进程的注册,用于定时检查遥控器是否正常工作
    Daemon_Init_Config_s daemon_conf = {
        .reload_count = 10, // 100ms未收到数据视为离线,遥控器的接收频率实际上是1000/14Hz(大约70Hz)
        .callback = FS_RCLostCallback,
        .owner_id = NULL, // 只有1个遥控器,不需要owner_id
    };
    rc_daemon_instance = DaemonRegister(&daemon_conf);

    rc_init_flag = 1;
    return fs_rc_ctrl;
}

uint8_t RemoteControlIsOnline()
{
    if (rc_init_flag)
        return DaemonIsOnline(rc_daemon_instance);
    return 0;
}

uint8_t FS_RemoteControlIsOnline(){
    if (rc_init_flag)
        return DaemonIsOnline(rc_daemon_instance);
    return 0;
}
