/**
 * @brief  4个电机同时换向
 * @param  dir: 0=正转，1=反转
 */
 #include "speed.h"
 
void MotorDir(uint8_t dir)
{
    if(dir == 0) // 正转
    {
		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1,8000);
		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2,0);
        // 电机2：IN1=1, IN2=0
		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3,8000);
		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4,0);
        // 电机3：IN1=1, IN2=0
		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1,8000);
		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2,0);
        // 电机4：IN1=1, IN2=0
		__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3,8000);
		__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4,0);
    }
    else // 反转
    {
         // 电机1：IN1=1, IN2=0
       	__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1,0);
		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2,8000);
        // 电机2：IN1=1, IN2=0
		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3,0);
		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4,8000);
        // 电机3：IN1=1, IN2=0
		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1,0);
		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2,8000);
        // 电机4：IN1=1, IN2=0
		__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3,0);
		__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4,8000);
    }
}

