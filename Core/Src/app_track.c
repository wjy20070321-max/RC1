#include "app_track.h"
#include "bsp_track.h"
#include "mecanum_controller.h" 

// 核心配置：根据循迹模块的实际硬件电平决定
// 如果你的模块压到黑线输出 1，则设为 1
// 如果你的模块压到黑线输出 0，则设为 0
#define SENSOR_ON_LINE  1  

// 定义一个全局控制结构体，方便调试和参数修改
Track_Ctrl_t TrackCtrl = {
    .error = 0.0f,
    .last_error = 0.0f,
    .base_speed = 800, // 默认巡线速度
    .kp = 80.0f,       // 比例系数 (转向灵敏度)
    .kd = 18.0f        // 微分系数 (抑制车头摆动震荡)
};

void App_Track_Init(void) {
    BSP_Track_Init();
}

/**
 * @brief 算法计算：获取当前偏离中心线的误差值
 */
float App_Track_Get_Error(void) {
    Track_Data_t t;
    BSP_Track_Read(&t);

    // 统一逻辑：归一化处理，使 t.chX == 1 时代表压住黑线
    #if SENSOR_ON_LINE == 0
        t.ch1 = !t.ch1; t.ch2 = !t.ch2; t.ch3 = !t.ch3; t.ch4 = !t.ch4;
        t.ch5 = !t.ch5; t.ch6 = !t.ch6; t.ch7 = !t.ch7; t.ch8 = !t.ch8;
    #endif

    // 计算当前看到黑线的传感器总数
    int sum = t.ch1 + t.ch2 + t.ch3 + t.ch4 + t.ch5 + t.ch6 + t.ch7 + t.ch8;

    // --- 出线丢失保护 ---
    if (sum == 0) {
        // 如果全没压到线，根据上一次的误差正负，判断是从左边漏线还是右边漏线，强行丢出边界值引导回线
        if (TrackCtrl.last_error > 0) return 5.0f;  
        if (TrackCtrl.last_error < 0) return -5.0f; 
        return 0.0f; 
    }

    // --- 加权平均法计算偏差 ---
    // 传感器编号: 1   2   3   4  ||  5   6   7   8
    // 权值分配:  -4  -3  -2  -1  ||  1   2   3   4
    float weighted_sum = t.ch1 * (-4.0f) + t.ch2 * (-3.0f) + 
                         t.ch3 * (-2.0f) + t.ch4 * (-1.0f) +
                         t.ch5 * ( 1.0f) + t.ch6 * ( 2.0f) + 
                         t.ch7 * ( 3.0f) + t.ch8 * ( 4.0f);

    TrackCtrl.error = weighted_sum / (float)sum;

    // ⚠️ Bug 修复提示：原本在这里直接给 last_error 赋值会导致微分项恒等于 0，已移至 Follow 函数中更新
    return TrackCtrl.error;
}

/**
 * @brief 执行循迹运动：计算PD输出并控制底盘
 */
void App_Track_Follow_Line(int base_speed) {
    float current_error = App_Track_Get_Error();
    
    // --- PD 控制器计算转向速度 ---
    // P(比例): 偏差越大，转得越快
    // D(微分): 偏差变化越快（摆动剧烈），给予反向阻力，防止“画龙”震荡
    float delta_error = current_error - TrackCtrl.last_error;
    float turn_adjust = (current_error * TrackCtrl.kp) + (delta_error * TrackCtrl.kd);
    
    // ✅ 运算完微分后，再在这里更新历史误差，确保 D 项真实生效
    TrackCtrl.last_error = current_error; 

    // 限制最大转向速度，防止摆头过猛翻车
    if(turn_adjust >  1500) turn_adjust =  1500;
    if(turn_adjust < -1500) turn_adjust = -1500;

    // 控制底盘执行
    Mecanum_Controller_Move(0, base_speed, (int)turn_adjust);
}

/**
 * @brief 🌟 新增：检测是否压到横线（供回HOME区计数托底使用）
 * @retval 1: 踩到横线, 0: 未踩到横线
 */
uint8_t App_Track_Check_Cross_Line(void) {
    Track_Data_t t;
    BSP_Track_Read(&t);

    // 统一逻辑电平
    #if SENSOR_ON_LINE == 0
        t.ch1 = !t.ch1; t.ch2 = !t.ch2; t.ch3 = !t.ch3; t.ch4 = !t.ch4;
        t.ch5 = !t.ch5; t.ch6 = !t.ch6; t.ch7 = !t.ch7; t.ch8 = !t.ch8;
    #endif

    // 统计有几个传感器同时踩在线上
    int sum = t.ch1 + t.ch2 + t.ch3 + t.ch4 + t.ch5 + t.ch6 + t.ch7 + t.ch8;

    // 💡 判定逻辑：正常的纵向循迹一般只会同时亮起 1~3 个灯
    // 当遇到垂直于车身的横线时，会突然触发大量的灯。这里设定 >= 5 个灯同时亮起即判定为横线。
    //（如果场地线很细或传感器离得远，可以根据实测下调到 4）
    if (sum >= 7) {
        return 1;
    }
    return 0;
}
