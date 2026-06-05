#include "bsp_motor.h"
#include "step_controller.h"
#include "mecanum_controller.h"

void BSP_Motor_Init(void) {
    Mecanum_Controller_Init();
}

// 兼容旧代码的接口
void BSP_Motor_Set_Speed(uint8_t motor_id, int32_t speed) {
    Step_Controller_Run(motor_id, speed);
}

void BSP_Motor_Stop_All(void) {
    Mecanum_Controller_Stop();
}

// 麦轮控制入口
void BSP_Mecanum_Move(float vx, float vy, float vw) {
    Mecanum_Controller_Move(vx, vy, vw);
}
