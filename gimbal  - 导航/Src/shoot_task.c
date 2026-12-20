#include "shoot_task.h"
#include "Filter.h"
#include "bsp_laser.h"
#include "Vision_Task.h"
#include "CAN_receive.h"
#include "SolveTrajectory.h"

#define shoot_laser_on() laser_on()   // 激光开启宏定义
#define shoot_laser_off() laser_off() // 激光关闭宏定义
ShootControl_t ShootControl;

Low_Pass_Filter_t ShootMotor_Left, ShootMotor_Right;

int ShotTime = 80;
int firetime=80;
uint16_t poke_spd_ref;
pid_type_def trigger_speed_motor_pid, trigger_Angle_motor_pid;
pid_type_def Fire_left_motor_pid;
pid_type_def Fire_right_motor_pid;
pid_type_def FireLeftMoment;
pid_type_def FireRightMoment;


fp32 Fire_left_speed_pid[3] = {13.0, 0.0, 10.0};
fp32 Fire_right_speed_pid[3] = {13.0, 0.0, 10.0};
fp32 FireLeftMomentPID[3] = {0.5, 0., 0.3};
fp32 FireRightMomentPID[3] = {0.5, 0., 0.3};
const fp32 TriggerAnglePID[3] = {TRIGGER_ANGLE_PID_KP, TRIGGER_ANGLE_PID_KI, TRIGGER_ANGLE_PID_KD};
const fp32 TriggerSpeedPID[3] = {TRIGGER_SPEED_PID_KP, TRIGGER_SPEED_PID_KI, TRIGGER_SPEED_PID_KD};
static void trigger_motor_turn_back(void);
extern 
void ShootInit(void)
{
    ShootControl.ShootMode = SHOOT_STOP;
    ShootControl.last_rc_s = RC_SW_UP;
    ShootControl.last_rc_T = RC_SW_DOWN;

    ShootControl.LeftFireData = get_shoot_fire_left_point();
    ShootControl.RightFireData = get_shoot_fire_right_point();
    ShootControl.TriggerData = get_shoot_trigger_measure_point();
    ShootControl.RC_data = get_remote_control_point();
		ShootControl.block_time = 0;
		ShootControl.TriggerMotor_pos_set = ShootControl.TriggerData->total_angle;
		poke_spd_ref = ShootControl.TriggerData->total_angle%36864;
	
    PID_init(&trigger_speed_motor_pid, PID_POSITION, TriggerSpeedPID, BULLET_ANG_PID_MAX_OUT, BULLET_ANG_PID_MAX_IOUT);
    PID_init(&trigger_Angle_motor_pid, PID_POSITION, TriggerAnglePID, BULLET_SPEED_PID_MAX_OUT, BUFFET_SPEED_PID_MAX_IOUT);

    PID_init(&Fire_left_motor_pid, PID_POSITION, Fire_left_speed_pid, FIRE_left_SPEED_PID_MAX_OUT, FIRE_left_SPEED_PID_MAX_IOUT);
    PID_init(&Fire_right_motor_pid, PID_POSITION, Fire_right_speed_pid, FIRE_right_SPEED_PID_MAX_OUT, FIRE_right_SPEED_PID_MAX_IOUT);
    PID_init(&FireLeftMoment, PID_POSITION, FireLeftMomentPID, FIRE_MOMENT_PID_MAX_OUT, FIRE_MOMENT_PID_MAX_IOUT);
    PID_init(&FireRightMoment, PID_POSITION, FireRightMomentPID, FIRE_MOMENT_PID_MAX_OUT, FIRE_MOMENT_PID_MAX_IOUT);

    Low_Pass_Filter_Init(&ShootMotor_Left, 2, 1.6);
    Low_Pass_Filter_Init(&ShootMotor_Right, 2, 1.6);
}

void ShootDataUpdata(void)
{
    ShootControl.LeftFireData = get_shoot_fire_left_point();
    ShootControl.RightFireData = get_shoot_fire_right_point();
    ShootControl.TriggerData = get_shoot_trigger_measure_point();
    ShootControl.RC_data = get_remote_control_point();
}

void ShootTask(void const *pvParameters)
{
    vTaskDelay(2);
    ShootInit();
    while (1)
    {
        Set_ShootMode();
        ShootDataUpdata();
        Set_ShootVal();

        CAN_CmdShoot(ShootControl.give_current[2],0, ShootControl.give_current[1], ShootControl.give_current[0]);

         osDelay(1);
    }
}

int8_t LAST_SHOOT_OFF_KEYBOARD = 0;

void Set_ShootMode(void)
{
    if ((switch_is_up(ShootControl.RC_data->rc.s[RC_Left]) /*&& switch_is_up(ShootControl.RC_data->rc.s[RC_Right])*/ && !switch_is_up(ShootControl.last_rc_s) && ShootControl.ShootMode == SHOOT_STOP)|| 
										((ShootControl.RC_data->key.v & SHOOT_OPEN_FIRE) && (!(LAST_SHOOT_OFF_KEYBOARD & SHOOT_OPEN_FIRE)) && (ShootControl.ShootMode == SHOOT_STOP)))
    {
        ShootControl.ShootMode = SHOOT_STAR;
    }
    else if ((switch_is_up(ShootControl.RC_data->rc.s[RC_Left]) && !switch_is_up(ShootControl.last_rc_s) && ShootControl.ShootMode != SHOOT_STOP /*&& switch_is_up(ShootControl.RC_data->rc.s[RC_Right])*/)|| 
										((ShootControl.RC_data->key.v & SHOOT_OPEN_FIRE) && !(LAST_SHOOT_OFF_KEYBOARD & SHOOT_OPEN_FIRE) && (ShootControl.ShootMode != SHOOT_STOP)))
    {
        ShootControl.ShootMode = SHOOT_STOP;
        ShotTime = 0;
    }
				if(ShootControl.RC_data->key.v&KEY_PRESSED_OFFSET_F)
		{
		TOP_CHASSIS=0.2f;
		
		}
		if(ShootControl.RC_data->key.v&KEY_PRESSED_OFFSET_R)
		{
		TOP_CHASSIS=0.0f;
		}
    ShootControl.last_rc_s = ShootControl.RC_data->rc.s[RC_Left];
		LAST_SHOOT_OFF_KEYBOARD=ShootControl.RC_data->key.v;

}

void Shoot_PIDCalc(void)
{

    Low_Pass_Filter_OUT(&ShootMotor_Left, ShootControl.LeftFireData->speed_rpm);
    Low_Pass_Filter_OUT(&ShootMotor_Right, ShootControl.RightFireData->speed_rpm);
#if Normal_Mode
    ShootControl.give_current[0] = PID_calc(&Fire_right_motor_pid, ShootControl.RightFireData->speed_rpm, ShootControl.Fire_right_speed_set);
    ShootControl.give_current[1] = PID_calc(&Fire_left_motor_pid, ShootControl.LeftFireData->speed_rpm, ShootControl.Fire_left_speed_set);
#else
    PID_calc(&Fire_right_motor_pid, ShootControl.RightFireData->speed_rpm, ShootControl.Fire_right_speed_set);
    PID_calc(&Fire_left_motor_pid, ShootControl.LeftFireData->speed_rpm, ShootControl.Fire_left_speed_set);

    ShootControl.give_current[0] = PID_calc(&FireRightMoment, ShootControl.RightFireData->given_current, Fire_right_motor_pid.out);
    ShootControl.give_current[1] = PID_calc(&FireLeftMoment, ShootControl.LeftFireData->given_current, Fire_left_motor_pid.out);

#endif

    PID_calc(&trigger_Angle_motor_pid, (fp32)ShootControl.TriggerData->total_angle, (fp32)ShootControl.TriggerMotor_pos_set);
    ShootControl.give_current[2] = PID_calc(&trigger_speed_motor_pid, ShootControl.TriggerData->speed_rpm, trigger_Angle_motor_pid.out);


}


void Set_ShootVal(void)
{ 	trigger_motor_turn_back();
    switch (ShootControl.ShootMode)
    {
    case SHOOT_STOP:
        ShootControl.Fire_left_speed_set = 0;
        ShootControl.Fire_right_speed_set = 0;
				    shoot_laser_off(); // 激光开启
        ShootControl.TriggerMotor_pos_set = ShootControl.TriggerData->total_angle;
				poke_spd_ref = ShootControl.TriggerData->total_angle%36864;
        Shoot_PIDCalc();
        break;
    case SHOOT_STAR:
        ShootControl.Fire_left_speed_set = - 6500.0f;
        ShootControl.Fire_right_speed_set = 6500.0f;
				    shoot_laser_on(); // 激光开启
        if (!switch_is_down(ShootControl.last_rc_T) && switch_is_down(ShootControl.RC_data->rc.s[RC_Left]))  //遥控器控制单发
        {
            ShootControl.TriggerMotor_pos_set += Single_Data;
						poke_spd_ref = ShootControl.TriggerData->total_angle%36864;
        }
        if (ShootControl.RC_data->rc.ch[4] > 600 || ShootControl.RC_data->mouse.press_l /*||(shoot_control == 0)*/)
        {
            ShotTime++;
        }
        if (ShotTime >= SHOOT_FULL_TIME && ShootControl.block_time == 0 && ( Refree_data.shooter_17mm_1_barrel_heat < 240))
        {
            ShootControl.TriggerMotor_pos_set += Single_Data;
						poke_spd_ref = ShootControl.TriggerData->total_angle%36864;
            ShotTime = 0; 
        }
				if (shoot_control == 1 && ShootControl.RC_data->key.v & KEY_PRESSED_OFFSET_R)
				{
         firetime++;
        }

				 if(  (ReceivedPacketVision.state) &&(shoot_control == 1) && (firetime >= SHOOT_CONTROL_TIME) && ( Refree_data.shooter_17mm_1_barrel_heat < 240)&&ShootControl.block_time == 0)  //视觉模式下发射
				 {     
					ShootControl.TriggerMotor_pos_set += Single_Data - sing_data;
					poke_spd_ref = ShootControl.TriggerData->total_angle % 36864;
					firetime=0;
					}
        ShootControl.last_rc_T = ShootControl.RC_data->rc.s[RC_Left];
        Shoot_PIDCalc();
        break;
    default:
        break;
    }
}

static void trigger_motor_turn_back(void)
{

  if (ShootControl.TriggerMotor_pos_set > ShootControl.TriggerData->total_angle + 5000)
  {
    ShootControl.block_time++;
  }
  else
  {
    ShootControl.block_time = 0;
  }
  if (ShootControl.block_time > 500)
  {
		ShootControl.TriggerMotor_pos_set		=  ShootControl.TriggerMotor_pos_set-36864;
		if(ShootControl.TriggerData->total_angle > ShootControl.TriggerMotor_pos_set)
    ShootControl.block_time = 0;
  }
}

//void Shoot_Heatlimit()
//{



//}
