// app_motion.c - 融合【方案一：模糊PID + 真实正运动学里程计】的版本
#include "app_motion.h"
#include "bsp_motor.h"
#include <math.h>
#include "cmsis_os.h"
#include "bsp_gyro.h" 
#include <stdlib.h>
#include "mecanum_controller.h" 
#include "fuzzy_pid.h" 

volatile float debug_show_angle = 0.0f;

// ==========================================
//   1. 机器人参数
// ==========================================
#define PI               3.1415926f
#define RAD_TO_DEG       57.2957f
#define DEG_TO_RAD       0.017453f

// 控制周期 (10ms = 0.01s = 100Hz)
#define DT               0.01f 

// ==========================================
//   2. 数据结构与全局变量
// ==========================================
typedef struct { float x, y, angle; } Pose_t;

typedef enum {
    MODE_IDLE = 0,  
    MODE_PID,         
    MODE_OPENLOOP     
} MotionMode_e;

static Pose_t Current_Pose = {0, 0, 0};
static Pose_t Target_Pose = {0, 0, 0};

// 🌟 修复: 删除了 static 并强制指定为 uint8_t 类型，方便 app_logic 外部调用
uint8_t Run_Mode = MODE_IDLE;

static FuzzyPID_TypeDef fuzzy_pid_x; 
static FuzzyPID_TypeDef fuzzy_pid_y;
static FuzzyPID_TypeDef fuzzy_pid_w; 

// ==========================================
//   3. 内部辅助函数
// ==========================================
float Get_Gyro_Angle(void) {
    return Gyro_Get_Angle(); 
}

void Mecanum_Apply(float vx, float vy, float vw) {
	Mecanum_Controller_Move(vy, vx, -vw);
}

// ==========================================
//   4. 外部接口实现
// ==========================================
void Motion_Stop(void) {
    Run_Mode = MODE_IDLE;
    Mecanum_Apply(0, 0, 0); 
}

void Motion_Move_OpenLoop(int dist_mm, int speed_mm_s) {
    if (dist_mm == 0) return;
    if (speed_mm_s <= 0) speed_mm_s = 100;
    uint32_t time_ms = (uint32_t)(fabs((float)dist_mm) * 1000.0f / speed_mm_s);
    float v_cmd = (dist_mm > 0) ? (float)speed_mm_s : -(float)speed_mm_s;
    Run_Mode = MODE_OPENLOOP;
    Mecanum_Apply(v_cmd, 0, 0); // 算法层统一用 X 轴作为前后
    osDelay(time_ms);
    Motion_Stop();
}

uint8_t Motion_Is_Arrived(void) {
    return (Run_Mode == MODE_IDLE) ? 1 : 0;
}

void Motion_Go_To(float x, float y, float target_angle) {
    Target_Pose.x = x;
    Target_Pose.y = y;
    Target_Pose.angle = target_angle; 
    
    fuzzy_pid_x.error_sum = 0; fuzzy_pid_x.error_last = 0;
    fuzzy_pid_y.error_sum = 0; fuzzy_pid_y.error_last = 0;
    fuzzy_pid_w.error_sum = 0; fuzzy_pid_w.error_last = 0;
    
    Run_Mode = MODE_PID;
}

void Motion_Adjust(float dx_body, float dy_body) {
    float rad = Current_Pose.angle * DEG_TO_RAD;
    float d_world_x = dx_body * cos(rad) - dy_body * sin(rad);
    float d_world_y = dx_body * sin(rad) + dy_body * cos(rad);

    Target_Pose.x = Current_Pose.x + d_world_x;
    Target_Pose.y = Current_Pose.y + d_world_y;
    Run_Mode = MODE_PID;
}

void Motion_Turn_To(float target_angle) {
    Target_Pose.x = Current_Pose.x;
    Target_Pose.y = Current_Pose.y;
    Target_Pose.angle = target_angle; 
    
    fuzzy_pid_x.error_sum = 0; fuzzy_pid_x.error_last = 0;
    fuzzy_pid_y.error_sum = 0; fuzzy_pid_y.error_last = 0;
    fuzzy_pid_w.error_sum = 0; fuzzy_pid_w.error_last = 0;
    
    Run_Mode = MODE_PID;
}

// ==========================================
//   5. 任务主循环 (修复了到位摆头震荡问题)
// ==========================================
void Task_Motion_Entry(void) {
    const float CRUISE_SPEED = 800.0f;
    const float ROTATE_SPEED = 300.0f; // 稍微给点力，防止转不动
    
    // 🌟 核心补丁：引入一个“锁定状态”，防止在边界反复横跳
    static uint8_t is_locked_w = 0; 
    static uint8_t is_locked_xy = 0;

    static float current_v_robot_x = 0.0f;
    static float current_v_robot_y = 0.0f;

    while(1) {
        Current_Pose.angle = Get_Gyro_Angle(); 
        float rad = Current_Pose.angle * DEG_TO_RAD;
        
        if (Run_Mode == MODE_IDLE) {
            Mecanum_Apply(0, 0, 0); 
            current_v_robot_x = 0; current_v_robot_y = 0;
            is_locked_w = 0; is_locked_xy = 0; // 重置锁定
        }
        else if (Run_Mode == MODE_PID) {
            float err_x_world = Target_Pose.x - Current_Pose.x;
            float err_y_world = Target_Pose.y - Current_Pose.y;
            float err_w = Target_Pose.angle - Current_Pose.angle; 
            
            if (err_w > 180.0f)  err_w -= 360.0f;
            if (err_w < -180.0f) err_w += 360.0f;

            float target_v_world_x = 0;
            float target_v_world_y = 0;
            float target_v_w = 0;

            // --- 1. 角度处理逻辑 (带迟滞补丁) ---
            if (is_locked_w) {
                // 如果已经锁定了（到了），除非误差大于 8 度，否则坚决不动
                if (fabs(err_w) > 8.0f) is_locked_w = 0; 
                else target_v_w = 0;
            } else {
                // 如果没锁定，只要大于 4 度就转
                if (fabs(err_w) > 4.0f) {
                    target_v_w = (err_w > 0) ? ROTATE_SPEED : -ROTATE_SPEED; 
                } else {
                    is_locked_w = 1; // 误差小了，立刻锁定
                    target_v_w = 0;
                }
            }

            // --- 2. 距离处理逻辑 (带迟滞补丁) ---
            float dist = sqrtf(err_x_world * err_x_world + err_y_world * err_y_world);
            if (is_locked_xy) {
                if (dist > 30.0f) is_locked_xy = 0; // 除非跑偏 3 厘米，否则不修正
                else { target_v_world_x = 0; target_v_world_y = 0; }
            } else {
                if (dist > 15.0f) {
                    target_v_world_x = (err_x_world / dist) * CRUISE_SPEED;
                    target_v_world_y = (err_y_world / dist) * CRUISE_SPEED;
                } else {
                    is_locked_xy = 1;
                    target_v_world_x = 0; target_v_world_y = 0;
                }
            }

            // --- 3. 速度转换与平滑 ---
            float target_v_robot_x = target_v_world_x * cos(rad) + target_v_world_y * sin(rad);
            float target_v_robot_y = -target_v_world_x * sin(rad) + target_v_world_y * cos(rad);

            const float SLOP = 25.0f; 
            if (target_v_robot_x - current_v_robot_x > SLOP) current_v_robot_x += SLOP;
            else if (target_v_robot_x - current_v_robot_x < -SLOP) current_v_robot_x -= SLOP;
            else current_v_robot_x = target_v_robot_x;

            if (target_v_robot_y - current_v_robot_y > SLOP) current_v_robot_y += SLOP;
            else if (target_v_robot_y - current_v_robot_y < -SLOP) current_v_robot_y -= SLOP;
            else current_v_robot_y = target_v_robot_y;

            // --- 4. 里程计更新 ---
            float actual_v_world_x = current_v_robot_x * cos(rad) - current_v_robot_y * sin(rad);
            float actual_v_world_y = current_v_robot_x * sin(rad) + current_v_robot_y * cos(rad);
            Current_Pose.x += actual_v_world_x * 0.01f; 
            Current_Pose.y += actual_v_world_y * 0.01f;

            // --- 5. 最终判定 ---
            if (is_locked_w && is_locked_xy) {
                Run_Mode = MODE_IDLE;
                Mecanum_Apply(0, 0, 0);
            } else {
                // 发送指令
                Mecanum_Apply(current_v_robot_x, current_v_robot_y, target_v_w);
            }
        }
        osDelay(10); 
    }
}
