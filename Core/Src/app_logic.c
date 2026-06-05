/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file    app_logic.c
 * @brief   机器人主控业务逻辑状态机 (核心跑点、视觉闭环、物料抓放)
 * @note    基于 FreeRTOS 任务调度，非阻塞式运行
 ******************************************************************************
 */
/* USER CODE END Header */

#include "app_logic.h"
#include "app_config.h"
#include "app_motion.h"
#include "app_mechanism.h"
#include "app_vision.h" 
#include "bsp_servo.h"   
#include "cmsis_os.h"   
#include <stdlib.h>
#include "app_track.h"
#include "mecanum_controller.h"
#include <math.h>

// ============================================================================
// [0] 🌟 实时调试仪表盘 (添加到 Keil 的 Watch 窗口查看)
// ============================================================================
typedef struct {
    uint32_t Current_State;     // 当前执行的状态机步骤号
    uint32_t Step_Time_ms;      // 当前步骤已经执行了多少毫秒
    uint8_t  T1_Pickup_Cnt;     // 任务一：已抓取个数
    uint8_t  T1_Place_Cnt;      // 任务一：已放置个数
    uint8_t  T2_Pickup_Cnt;     // 任务二：已抓取个数
    uint8_t  T2_Place_Cnt;      // 任务二：已放置个数
    uint8_t  Home_Line_Cnt;     // 回库时压到的横线数
    float    Vision_Dx;         // 实时视觉 X 偏差 (左右)
    float    Vision_Dy;         // 实时视觉 Y 偏差 (前后)
} Logic_Debug_Dashboard_t;

volatile Logic_Debug_Dashboard_t App_Debug = {0};

// ============================================================================
// [1] 外部函数与全局共享变量声明
// ============================================================================
extern int Find_Slot(BlockColor_e target); 
extern uint8_t App_Track_Check_Cross_Line(void); 

// ============================================================================
// [2] 机械臂/转盘物理参数与引脚角度标定
// ============================================================================
// 📌 舵机引脚对照提醒：
// SERVO_LIFT  对应 PB8  (升降舵机)
// SERVO_HORI  对应 PB9  (水平舵机)
// SERVO_DISC  对应 PB14 (圆盘拨盘舵机)

// 🛠️ 机构车顶折叠与展开角度标定
#define RE_LIFT_FOLD_ANGLE    200.0f   // 初始：叠在车顶时，升降PB8的角度
#define RE_HORI_FOLD_ANGLE    50.0f    // 初始：叠在车顶时，水平PB9的角度

#define RE_LIFT_DEPLOY_ANGLE  90.0f    // 展开：转动到下方工作位置时，升降PB8的角度
#define RE_HORI_DEPLOY_ANGLE  75.0f    // 展开：转动到下方工作位置时，水平PB9的角度

// 任务一取料时，圆盘对应的5个精准物理槽位角度 (PB14)
static const float Intake_Angles[5] = {35.0f, 90.0f, 143.0f, 197.0f, 251.0f};

// 任务方案结果存储数组
static BlockColor_e T1_Target_Order[5] = {COLOR_NONE}; 
static BlockColor_e T2_Target_Order[3] = {COLOR_NONE}; 

// ==========================================
// 1. 坐标数据库 (根据场地实测修改 !!!)
// ==========================================
typedef struct {
    float x;
    float y;
    float angle; // 车头朝向 (-180 ~ 180)
} Point_t;

// --- 常用点 ---
const Point_t P_HOME = {-5500, 500, 3};

// --- 任务一 ---
const Point_t P_T1_QR      = {700, 1300, 90};   // 任务一扫码点
const Point_t P_T1_LINE    = {400, 1100, 90};   // 任务一上线点 (到这以后开始巡线)

// 任务一：5个圆环的“粗调点”
const Point_t P_T1_PLACE[5] = {
    {-1600, 0,  0}, // 圆环 A
    {-2200, -400,  0}, // 圆环 B
    {-1600, -1700, 0}, // 圆环 C
    {-2200, -1950, 0}, // 圆环 D
    {-2200, -2950, 0}  // 圆环 E
};

// --- 任务二 ---
const Point_t P_T2_QR      = {-2600, -2550, -90};   // 任务二扫码点
const Point_t P_T2_LINE    = {-2700, -2550, -90};
// 任务二：领奖台
const Point_t P_T2_PODIUM[3] = {
    {-2130, -190, 0}, // 冠军 (High)        //（正前，正左，角度）
    {-2130, 420,  1}, // 亚军 (Mid)
    {-2130, 970, 1}  // 季军 (Low)
};

// ==========================================
// 2. 状态机定义
// ==========================================
typedef enum {
    STEP_IDLE = 0,          // 待机
    STEP_WAIT_PE0,          // 🌟 替换原来的等待：检测 PE0 开关拨动
    STEP_DEPLOY_START,      // 🌟 机构展开：PB8和PB9配合将圆盘从车顶转下来
    STEP_DEPLOY_WAIT,       // 🌟 展开等待：给舵机充足时间转动并锁定转盘位置

    // --- 任务一 ---
    STEP_T1_GO_QR,      // 去扫码
    STEP_T1_SCAN_QR,    // 扫码中
    
    STEP_T1_GO_LINE,       // 去上线点
    STEP_T1_TRACK_AND_EAT, // 巡线并模拟吃物块
    STEP_T1_EATING_WAIT,   // 模拟吃物块的停顿时间
    
    STEP_T1_GO_PLACE,   // 去放置点
    STEP_T1_ALIGN,      // 视觉对准
    STEP_T1_ACTION,     // 模拟执行放置
    STEP_T1_NEXT,       // 判断下一个

    // --- 任务二 ---
    STEP_T2_GO_QR,
    STEP_T2_SCAN_QR,
    
    STEP_T2_GO_LINE,       // 去任务二上线点
    STEP_T2_TRACK_BLIND,   // 盲走巡线区 (不检测物块)
    STEP_T2_TRACK_AND_EAT, // 巡线并进货
    STEP_T2_EATING_WAIT,   // 模拟吃货物等待
    
    STEP_T2_GO_PODIUM,  // 去领奖台
    STEP_T2_ALIGN,      // 视觉对准
    STEP_T2_ACTION,     // 模拟放置动作
    STEP_T2_NEXT,       // 判断下一个

    // --- 结束 ---
    STEP_HOME,
    STEP_HOME_COMPENSATE,   // 定点跑完还没数够3条线，补偿盲退
    STEP_HOME_OVERSHOOT,    // 数到第3条线后，额外多退0.5秒确保完全入库
    STEP_FINISH
} Step_e;

// ==========================================
// 3. 全局变量
// ==========================================
static Step_e Current_Step = STEP_IDLE;    // 当前状态
static uint32_t Step_Start_Tick = 0;       // 状态开始时间戳

// 循环计数器
static uint8_t Idx_Place = 0;   // 0~4 (任务一圆环)
static uint8_t Idx_Pickup = 0;  // 0~4 (任务一进货)
static uint8_t Idx_Podium = 0;  // 0~2 (任务二领奖台)

// 回HOME区专用变量
static uint8_t Home_Line_Count = 0; // 横线计数
static uint8_t Last_Line_State = 0; // 上一次的灰度状态 (用于上升沿检测)

// ==========================================
// 4. 辅助函数
// ==========================================
static void GoTo(Step_e step) {
    Current_Step = step;
    Step_Start_Tick = HAL_GetTick();    // 记录状态开始时间
}

static uint8_t Is_Timeout(uint32_t ms) {
    return ((HAL_GetTick() - Step_Start_Tick) > ms);
}

// 外部接口：返回 1 说明检测到整条横线，返回 0 说明没有
extern uint8_t App_Track_Check_Cross_Line(void); 

// ==========================================
// 5. 核心逻辑 (在 FreeRTOS 任务中调用)
// ==========================================
void Logic_Run(void) {
    
    // --------------------------------------------------------
    // [局部变量集中定义区] 
    // --------------------------------------------------------
    BlockColor_e detected;       
    BlockColor_e t2_detected;    
    float dx = 0.0f, dy = 0.0f;  
    float t2_dx = 0.0f, t2_dy = 0.0f; 
    uint32_t t1_act_time = 0;    
    uint32_t t2_act_time = 0;    
    uint8_t curr_line = 0;       
    uint8_t comp_line = 0;       
    BlockColor_e req_color;      
    BlockColor_e req_id;         
    int used_slot = 0;           

    static Step_e Last_Step = STEP_IDLE;
    uint8_t step_changed = (Current_Step != Last_Step);
    Last_Step = Current_Step;
    
    // ========================================================================
    // 🚨 全局高优先级急停【直接复位 Reset】拦截器
    // ========================================================================
    // 只要系统已经发车（不处于空闲和发车等待状态），实时监控 PE0
    if (Current_Step != STEP_IDLE && Current_Step != STEP_WAIT_PE0) {
        
        // 🌟 修改点 1：当 PE0 被拨到【高电平 1 (SET)】时，触发系统复位重置
        if (HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_0) == GPIO_PIN_SET) { 
            Motion_Stop();                                      // 1. 底盘紧急刹车
            Vision_Send_Stop();                                 // 2. 关闭视觉识别
            
            // 3. 直接调用内核复位函数，使单片机发生硬件级重启（Reset）
            __disable_irq();                                    // 屏蔽所有中断，防止复位被打断
            NVIC_SystemReset();                                 // 触发内核软件复位
            
            while(1);                                           // 堵死等待复位生效
        }
    }
    // ========================================================================

    // 实时更新仪表盘数据
    App_Debug.Current_State = (uint32_t)Current_Step;
    App_Debug.Step_Time_ms  = HAL_GetTick() - Step_Start_Tick;
    App_Debug.T1_Pickup_Cnt = Idx_Pickup;
    App_Debug.T1_Place_Cnt  = Idx_Place;
    App_Debug.T2_Pickup_Cnt = Idx_Pickup; 
    App_Debug.T2_Place_Cnt  = Idx_Podium;
    App_Debug.Home_Line_Cnt = Home_Line_Count;

    #define CHASSIS_DEBUG_MODE 0

#if CHASSIS_DEBUG_MODE == 1
    // (底盘测试代码)
    extern uint8_t Run_Mode;
    Run_Mode = 2; 
    extern void Mecanum_Apply(float vx, float vy, float vw);

    static uint32_t test_start_tick = 0;
    if (test_start_tick == 0) test_start_tick = HAL_GetTick(); 
    uint32_t elapsed = (HAL_GetTick() - test_start_tick) % 15000; 

    if (elapsed < 3000) Mecanum_Apply(500.0f, 0.0f, 0.0f);        
    else if (elapsed < 5000) Mecanum_Apply(0.0f, 0.0f, 0.0f);          
    else if (elapsed < 8000) Mecanum_Apply(0.0f, 500.0f, 0.0f);        
    else if (elapsed < 10000) Mecanum_Apply(0.0f, 0.0f, 0.0f);         
    else if (elapsed < 13000) Mecanum_Apply(0.0f, 0.0f, 500.0f);       
    else Mecanum_Apply(0.0f, 0.0f, 0.0f);          
    
    osDelay(10);
    return; 
    
#else
    
    // =================================================================
    // 🤖 正式状态机流程（CHASSIS_DEBUG_MODE == 0 时执行）
    // =================================================================
    switch (Current_Step) {
        
        case STEP_IDLE:
            GoTo(STEP_WAIT_PE0); // 进电直接切入等待开关状态
            break;

        case STEP_WAIT_PE0:
            if (step_changed) {
                // 刚开机，强制使 PB8 升降与 PB9 水平舵机锁死在车顶折叠状态
                Servo_Set_Angle(SERVO_LIFT, RE_LIFT_FOLD_ANGLE);
                Servo_Set_Angle(SERVO_HORI, RE_HORI_FOLD_ANGLE);
                
                // 🌟 整合上一问的修复：让大饼转盘在开机时强制归零，防止初始角度盲区
                Servo_Set_Angle(SERVO_DISC, 0.0f); 
                
                // 清空库存内存
                extern BlockColor_e Slot_Memory[5];
                {
                    int i;
                    for(i=0; i<5; i++) Slot_Memory[i] = COLOR_NONE;
                }
            }
            
            // 🌟 修改点 2：因为高电平(1)变成了复位，所以发车条件必须改为【低电平 0 (RESET)】
            if (HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_0) == GPIO_PIN_RESET) { 
                GoTo(STEP_DEPLOY_START); // 开关处于低电平，立刻发车并下放机构
            }
            break;

        case STEP_DEPLOY_START:
            if (step_changed) {
                // 正式启动：升降与水平舵机同时动作，把圆盘从车顶滑落下来
                Servo_Set_Angle(SERVO_LIFT, RE_LIFT_DEPLOY_ANGLE);
                Servo_Set_Angle(SERVO_HORI, RE_HORI_DEPLOY_ANGLE);
            }
            
            if (Is_Timeout(1500)) { 
                GoTo(STEP_DEPLOY_WAIT); 
            }
            break;

        case STEP_DEPLOY_WAIT:
            if (step_changed) {
                // 机构下放落地后，拨盘舵机对准第一个槽位
                Servo_Set_Angle(SERVO_DISC, Intake_Angles[0]);
            }
            if (Is_Timeout(500)) {
                GoTo(STEP_T1_GO_QR); 
            }
            break;

// ----------------------------------------------------------------------------
// [阶段 1] 任务一：二维码识别与数据解析
// ----------------------------------------------------------------------------
        case STEP_T1_GO_QR:
            if (step_changed) { 
                Motion_Go_To(P_T1_QR.x, P_T1_QR.y, P_T1_QR.angle);
            }
            if (Motion_Is_Arrived()) {
                GoTo(STEP_T1_SCAN_QR);
            }
            break;

        case STEP_T1_SCAN_QR:
            if (step_changed) Vision_Send_Scan_QR(); 
            
            if (Vision_Is_QR_Ready()) {
                uint8_t qr_num = (uint8_t)atoi(Vision_QR_String);
                Get_Task1_Sequence(qr_num, T1_Target_Order);
                Vision_Clear_QR_Flag();
                GoTo(STEP_T1_GO_LINE);
            }
            
            if (Is_Timeout(1500)) { 
                Get_Task1_Sequence(1, T1_Target_Order);
                GoTo(STEP_T1_GO_LINE);
            }
            break;

// ----------------------------------------------------------------------------
// [阶段 2] 任务一：灰度循迹取料与视觉换挡
// ----------------------------------------------------------------------------
        case STEP_T1_GO_LINE:
            if (step_changed) Motion_Go_To(P_T1_LINE.x, P_T1_LINE.y, P_T1_LINE.angle);
            if (Motion_Is_Arrived()) {
                Idx_Pickup = 0; 
                Servo_Set_Angle(SERVO_DISC, Intake_Angles[0]); 
                Vision_Send_Identify_Color(); 
                GoTo(STEP_T1_TRACK_AND_EAT); 
            }
            break;

        case STEP_T1_TRACK_AND_EAT:
            App_Track_Follow_Line(1000); 
            
            detected = (BlockColor_e)Vision_Get_Color_Result();
            if (detected != COLOR_NONE) {
                extern BlockColor_e Slot_Memory[5];
                Slot_Memory[Idx_Pickup] = detected;
                GoTo(STEP_T1_EATING_WAIT); 
            }
            break;

        case STEP_T1_EATING_WAIT:
            App_Track_Follow_Line(500); 
            
            if (Is_Timeout(900)) { 
                Idx_Pickup++; 
                if (Idx_Pickup >= 5) { 
                    Servo_Set_Angle(SERVO_DISC, Intake_Angles[4] + 30.0f);
                    Idx_Place = 0; 
                    Motion_Stop();
                    Vision_Send_Stop(); 
                    GoTo(STEP_T1_GO_PLACE);
                } else {
                    Servo_Set_Angle(SERVO_DISC, Intake_Angles[Idx_Pickup]);
                    Vision_Send_Identify_Color(); 
                    GoTo(STEP_T1_TRACK_AND_EAT);
                }
            }
            break;
            
// ----------------------------------------------------------------------------
// [阶段 3] 任务一：圆环视觉闭环对准与放置动作
// ----------------------------------------------------------------------------
        case STEP_T1_GO_PLACE:
            if (step_changed) {
                Motion_Go_To(P_T1_PLACE[Idx_Place].x, P_T1_PLACE[Idx_Place].y, P_T1_PLACE[Idx_Place].angle);
            }
            if (Motion_Is_Arrived()) {
                GoTo(STEP_T1_ALIGN);
            }
            break;

        case STEP_T1_ALIGN:
            if (step_changed) {
                req_color = T1_Target_Order[Idx_Place];
                Mech_Turntable_Prepare(req_color); 
                Vision_Send_Find_Ring();           
            }
            
            if (Vision_Get_Ring_Delta(&dx, &dy)) {
                App_Debug.Vision_Dx = dx;
                App_Debug.Vision_Dy = dy;

                if (fabs(dx) < 12.0f && fabs(dy) < 12.0f) {
                    Motion_Stop();
                    GoTo(STEP_T1_ACTION); 
                } else {
                    float vx = dy * 1.3f; 
                    float vy = dx * 1.3f; 
                    
                    extern void Mecanum_Apply(float vx, float vy, float vw);
                    extern uint8_t Run_Mode;
                    Run_Mode = 2; 
                    Mecanum_Apply(vx, vy, 0.0f); 
                }
            }
            if (Is_Timeout(2500)) { 
                Motion_Stop();
                GoTo(STEP_T1_ACTION);
            }
            break;

        case STEP_T1_ACTION:
            if (step_changed) {
                extern uint8_t Run_Mode;
                Run_Mode = 2; 
                Vision_Send_Stop(); 
            }
            
            t1_act_time = HAL_GetTick() - Step_Start_Tick;
            extern void Mecanum_Apply(float vx, float vy, float vw);
            
            if (t1_act_time < 500) {
                Mecanum_Apply(450.0f, 0.0f, 0.0f); 
            } 
            else if (t1_act_time < 1100) {
                Mecanum_Apply(-450.0f, 0.0f, 0.0f); 
            } 
            else {
                Mecanum_Apply(0.0f, 0.0f, 0.0f); 
                req_color = T1_Target_Order[Idx_Place];
                used_slot = Find_Slot(req_color);
                extern BlockColor_e Slot_Memory[5];
                Slot_Memory[used_slot] = COLOR_NONE; 
                
                GoTo(STEP_T1_NEXT);
            }
            break;

        case STEP_T1_NEXT:
            Idx_Place++; 
            if (Idx_Place >= 5) {
                GoTo(STEP_T2_GO_QR); 
            } else {
                GoTo(STEP_T1_GO_PLACE); 
            }
            break;

// ----------------------------------------------------------------------------
// [阶段 4] 任务二：二维码解析与取料逻辑
// ----------------------------------------------------------------------------
        case STEP_T2_GO_QR:
            if (step_changed) Motion_Go_To(P_T2_QR.x, P_T2_QR.y, P_T2_QR.angle);
            if (Motion_Is_Arrived()) GoTo(STEP_T2_SCAN_QR);
            break;

        case STEP_T2_SCAN_QR:
            if (step_changed) Vision_Send_Scan_QR();
            if (Vision_Is_QR_Ready()) {
                uint8_t qr_num = (uint8_t)atoi(Vision_QR_String);
                Get_Task2_Sequence(qr_num, T2_Target_Order);
                Vision_Clear_QR_Flag();
                GoTo(STEP_T2_GO_LINE);
            }
            if (Is_Timeout(1500)) {
                Get_Task2_Sequence(1, T2_Target_Order);
                GoTo(STEP_T2_GO_LINE);
            }
            break;
            
        case STEP_T2_GO_LINE:
            if (step_changed) Motion_Go_To(P_T2_LINE.x, P_T2_LINE.y, P_T2_LINE.angle);
            if (Motion_Is_Arrived()) {
                Idx_Pickup = 0; 
                Servo_Set_Angle(SERVO_DISC, Intake_Angles[0]); 
                GoTo(STEP_T2_TRACK_BLIND); 
            }
            break;
            
        case STEP_T2_TRACK_BLIND:
            App_Track_Follow_Line(1000); 
            if (Is_Timeout(900)) { 
                Vision_Send_Identify_Color(); 
                GoTo(STEP_T2_TRACK_AND_EAT); 
            }
            break;
            
        case STEP_T2_TRACK_AND_EAT:
            App_Track_Follow_Line(1000); 
            
            t2_detected = (BlockColor_e)Vision_Get_Color_Result();
            if (t2_detected != COLOR_NONE) {
                extern BlockColor_e Slot_Memory[5];
                Slot_Memory[Idx_Pickup] = t2_detected; 
                GoTo(STEP_T2_EATING_WAIT); 
            }
            break;

        case STEP_T2_EATING_WAIT:
            App_Track_Follow_Line(500);
            if (Is_Timeout(900)) {
                Idx_Pickup++;
                if (Idx_Pickup >= 3) { 
                    Servo_Set_Angle(SERVO_DISC, Intake_Angles[2] + 30.0f); 
                    Idx_Podium = 0;
                    Motion_Stop();
                    Vision_Send_Stop();
                    GoTo(STEP_T2_GO_PODIUM); 
                } else {
                    Servo_Set_Angle(SERVO_DISC, Intake_Angles[Idx_Pickup]);
                    Vision_Send_Identify_Color();
                    GoTo(STEP_T2_TRACK_AND_EAT); 
                }
            }
            break;

// ----------------------------------------------------------------------------
// [阶段 5] 任务二：高空领奖台视觉闭环对准与放置
// ----------------------------------------------------------------------------
        case STEP_T2_GO_PODIUM:
            if (step_changed) {
                Motion_Go_To(P_T2_PODIUM[Idx_Podium].x, P_T2_PODIUM[Idx_Podium].y, P_T2_PODIUM[Idx_Podium].angle);
            }
            if (Motion_Is_Arrived()) GoTo(STEP_T2_ALIGN);     
            break;

        case STEP_T2_ALIGN:
            if (step_changed) {
                Servo_Set_Angle(SERVO_LIFT, LIFT_HEIGHT_HIGH); 
                req_id = T2_Target_Order[Idx_Podium];
                Mech_Turntable_Prepare(req_id);                
                Vision_Send_Find_Ring(); 
            }
            
            if (Vision_Get_Ring_Delta(&t2_dx, &t2_dy)) {
                App_Debug.Vision_Dx = t2_dx;
                App_Debug.Vision_Dy = t2_dy;

                if (fabs(t2_dx) < 12.0f && fabs(t2_dy) < 12.0f) {
                    Motion_Stop();
                    GoTo(STEP_T2_ACTION); 
                } else {
                    float vx = t2_dy * 1.3f;
                    float vy = t2_dx * 1.3f;
                    extern void Mecanum_Apply(float vx, float vy, float vw);
                    extern uint8_t Run_Mode;
                    Run_Mode = 2;
                    Mecanum_Apply(vx, vy, 0.0f);
                }
            }
            if (Is_Timeout(3000)) {
                Motion_Stop();
                GoTo(STEP_T2_ACTION);
            }
            break;

        case STEP_T2_ACTION:
            if (step_changed) {
                extern uint8_t Run_Mode;
                Run_Mode = 2;
                Vision_Send_Stop();
            }
            
            t2_act_time = HAL_GetTick() - Step_Start_Tick;
            extern void Mecanum_Apply(float vx, float vy, float vw);
            
            if (t2_act_time < 500) {
                Mecanum_Apply(400.0f, 0.0f, 0.0f); 
            } else if (t2_act_time < 1100) {
                Mecanum_Apply(-400.0f, 0.0f, 0.0f); 
            } else {
                Mecanum_Apply(0.0f, 0.0f, 0.0f); 
                
                Servo_Set_Angle(SERVO_LIFT, LIFT_HEIGHT_GROUND); 
                req_id = T2_Target_Order[Idx_Podium];
                used_slot = Find_Slot(req_id);
                extern BlockColor_e Slot_Memory[5];
                Slot_Memory[used_slot] = COLOR_NONE;
                
                osDelay(500); 
                GoTo(STEP_T2_NEXT);
            }
            break;
            
        case STEP_T2_NEXT:
            Idx_Podium++;
            if (Idx_Podium >= 3) GoTo(STEP_HOME); 
            else GoTo(STEP_T2_GO_PODIUM);
            break;

// ----------------------------------------------------------------------------
// [阶段 6] 终点回库：里程漂移补救与安全锁死
// ----------------------------------------------------------------------------
        case STEP_HOME:
            if (step_changed) {
                Motion_Go_To(P_HOME.x, P_HOME.y, P_HOME.angle);
                Home_Line_Count = 0; Last_Line_State = 0;
            }
            
            curr_line = App_Track_Check_Cross_Line();
            if (curr_line && !Last_Line_State) Home_Line_Count++;
            Last_Line_State = curr_line;

            if (Motion_Is_Arrived()) { 
                if (Home_Line_Count >= 3) GoTo(STEP_HOME_OVERSHOOT); 
                else GoTo(STEP_HOME_COMPENSATE); 
            }
            break;

        case STEP_HOME_COMPENSATE:
            if (step_changed) {
                extern void Mecanum_Apply(float vx, float vy, float vw);
                extern uint8_t Run_Mode;
                Run_Mode = 2; 
                Mecanum_Apply(-300.0f, 0.0f, 0.0f);
            }
            
            comp_line = App_Track_Check_Cross_Line();
            if (comp_line && !Last_Line_State) Home_Line_Count++;
            Last_Line_State = comp_line;

            if (Home_Line_Count >= 3) GoTo(STEP_HOME_OVERSHOOT);
            break;

        case STEP_HOME_OVERSHOOT:
            if (step_changed) {
                extern void Mecanum_Apply(float vx, float vy, float vw);
                extern uint8_t Run_Mode;
                Run_Mode = 2;
                Mecanum_Apply(-300.0f, 0.0f, 0.0f); 
            }
            
            if (Is_Timeout(500)) { 
                Motion_Stop();
                GoTo(STEP_FINISH);
            }
            break;

        case STEP_FINISH:
            if (step_changed) Motion_Stop(); 
            break;
            
        default: 
            GoTo(STEP_IDLE); 
            break;
    }
    #endif
}
