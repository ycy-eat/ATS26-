#include "bsp_pid.h"
#include "referee.h"
#include "CAN_receive.h"
#include "referee_usart_task.h"
//SystemPIDCalc_t SystemPIDCalc;
//CAN_Send_t CANSendData;
CAN_Send_t_YU CANSendData_YU;

ReceiveDataRobotCmd_s RECEIVE_ROBOT_CMD_DATA = {0};
extern RobotCmdData_t ROBOT_CMD_DATA; 

extern power_heat_data_t power_heat_data;
extern shoot_data_t shoot_data;
extern game_status_t game_state;	
extern robot_status_t robot_state;	
static uint8_t Frequency = 0;
uint8_t FreTime=0;
extern uint8_t sentry_hurting;
gimbal_control_t gimbal_control;
extern uint8_t vwz;

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	  FreTime++;
	  CANSendData_YU.navigation_data = get_navigation_data_point();
	
      if(htim->Instance == TIM2)
    {
			Frequency++;
		if(Frequency == 1)
		{
			CAN_CmdBoard3(&RECEIVE_ROBOT_CMD_DATA,sentry_hurting);
			CAN_CmdBoard4(Vision_ID,power_heat_data.shooter_17mm_barrel_heat,robot_state.shooter_barrel_cooling_value,robot_state.shooter_barrel_heat_limit);
//			CAN_CmdBoard4(Vision_ID,power_heat_data.shooter_17mm_barrel_heat,RECEIVE_ROBOT_CMD_DATA.data.speed_vector.stop,shoot_data.initial_speed);
						 
		}
		else if(Frequency == 2)
		{
			CAN_CmdBoard6(shoot_data.initial_speed);
			CAN_CmdBoard8(robot_state.current_HP,game_state.game_progress,robot_state.shooter_barrel_cooling_value,vwz);
			CAN_CmdBoard9(game_state.stage_remain_time);
		}
		if(Frequency >= 3)
			Frequency = 0;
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

