#include "bsp_pid.h"
#include "Vision.h"
#include "Vision_Task.h"
#include "CAN_receive.h"
//SystemPIDCalc_t SystemPIDCalc;
//CAN_Send_t CANSendData;
CAN_Send_t_YU CANSendData_YU;
extern uint8_t Vision_state;

static uint8_t Frequency = 0;
uint8_t FreTime=0;
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	  FreTime++;
    CANSendData_YU.RC = get_remote_control_point();
    CANSendData_YU.gimbal_data = get_gimlal_data();
//	  CANSendData_YU.navigation_data = get_navigation_data_point();
	
    if(htim->Instance == TIM2)
    {
			Frequency++;
      if(Frequency % 2 == 0 )
        {
					CAN_cmd_gimbal_2(yaw_can_set_current);
					
					CAN_cmd_gimbal(pitch_can_set_current);
			
					CAN_cmd_gimbal_3(yaw2_can_set_current);
				}
					
			
				 if(Frequency >= 10)
    {
        Frequency = 0;
    }
    }
		
		if(htim->Instance == TIM6)
		{
				CAN_CmdBoard(CANSendData_YU.RC->rc.ch[0], CANSendData_YU.RC->rc.ch[1], CANSendData_YU.RC->rc.ch[2], CANSendData_YU.RC->rc.s[1], CANSendData_YU.RC->rc.s[0]);
				CAN_CmdBoard2(CANSendData_YU.RC->rc.ch[4], CANSendData_YU.RC->key.v, CANSendData_YU.gimbal_data->gimbal_yaw_motor.offset_ecd, CANSendData_YU.gimbal_data->gimbal_yaw_motor.gimbal_motor_measure->ecd);
			CAN_CmdBoard5(Vision_state);
 		}

   
}

/*
增益系数：T = 0.001
转动惯量：J = 1
摩擦系数：f = 1
角速度/力矩：G（s） = 1/（s+1）
前馈环节：Gf(s) = s+1
输出：out = in' + in = (in - last_in)/T + in;
*/
float last_in = 0;
float T = 0.0001;
float forwardfeed(float in)
{
	float out;
	out = (in - last_in)/T + in;
	last_in = in;
	return out;
}

float last_in_p = 0;
float T_p = 0.0001;
float forwardfeed_p(float in)
{
	float out;
	out = (in - last_in_p)/T_p + in;
	last_in_p = in;
	return out;
}

void Feedforward_Init(Feedforward_t *ff, float kf_init)
{
    ff->kf = kf_init;
    ff->last_in = 0.0f;
}

float Feedforward_Update(Feedforward_t *ff, float in)
{
    float err = in - ff->last_in;
    float out = ff->kf * err;
    ff->last_in = in;
    return out;
}

