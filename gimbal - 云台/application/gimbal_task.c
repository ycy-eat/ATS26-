#include "gimbal_task.h"
#include "main.h"
#include "cmsis_os.h"
#include "arm_math.h"
#include "CAN_receive.h"
#include "user_lib.h"
#include "detect_task.h"
#include "remote_control.h"
#include "gimbal_behaviour.h"
#include "INS_task.h"
#include "pid.h"
#include "Vision_Task.h"
#include "usart.h"
#include "ahrs.h"

#define ecd_format(ecd)         \
    {                           \
        if ((ecd) > ECD_RANGE)  \
            (ecd) -= ECD_RANGE; \
        else if ((ecd) < 0)     \
            (ecd) += ECD_RANGE; \
    }

#define gimbal_total_pid_clear(gimbal_clear)                                                   \
    {                                                                                          \
        gimbal_PID_clear(&(gimbal_clear)->gimbal_yaw_motor.gimbal_motor_absolute_angle_pid);   \
        gimbal_PID_clear(&(gimbal_clear)->gimbal_yaw_motor.gimbal_motor_relative_angle_pid);   \
        PID_clear(&(gimbal_clear)->gimbal_yaw_motor.gimbal_motor_gyro_pid);                    \
        PID_clear(&(gimbal_clear)->gimbal_yaw_motor.gimbal_motor_gyro_pid2); 				   \
        gimbal_PID_clear(&(gimbal_clear)->gimbal_pitch_motor.gimbal_motor_absolute_angle_pid); \
        gimbal_PID_clear(&(gimbal_clear)->gimbal_pitch_motor.gimbal_motor_relative_angle_pid); \
        PID_clear(&(gimbal_clear)->gimbal_pitch_motor.gimbal_motor_gyro_pid);                  \
		gimbal_PID_clear(&(gimbal_clear)->gimbal_yaw2_motor.gimbal_motor_absolute_angle_pid);  \
		gimbal_PID_clear(&(gimbal_clear)->gimbal_yaw2_motor.gimbal_motor_relative_angle_pid);  \
		PID_clear(&(gimbal_clear)->gimbal_yaw2_motor.gimbal_motor_gyro_pid);                   \
    }
#define rc_deadband_limit(input, output, dealine)        \
    {                                                    \
        if ((input) > (dealine) || (input) < -(dealine)) \
        {                                                \
            (output) = (input);                          \
        }                                                \
        else                                             \
        {                                                \
            (output) = 0;                                \
        }                                                \
    }
#define gimbal_cali_gyro_judge(gyro, cmd_time, angle_set, angle, ecd_set, ecd, step) \
    {                                                                                \
        if ((gyro) < GIMBAL_CALI_GYRO_LIMIT)                                         \
        {                                                                            \
            (cmd_time)++;                                                            \
            if ((cmd_time) > GIMBAL_CALI_STEP_TIME)                                  \
            {                                                                        \
                (cmd_time) = 0;                                                      \
                (angle_set) = (angle);                                               \
                (ecd_set) = (ecd);                                                   \
                (step)++;                                                            \
            }                                                                        \
        }                                                                            \
    }
#if INCLUDE_uxTaskGetStackHighWaterMark
uint32_t gimbal_high_water;
#endif

static void gimbal_init(gimbal_control_t *init);
static void gimbal_feedback_update(gimbal_control_t *feedback_update);
static void gimbal_mode_change_control_transit(gimbal_control_t *mode_change);
static fp32 motor_ecd_to_angle_change(uint16_t ecd, uint16_t offset_ecd);
static void gimbal_motor_absolute_angle_control(gimbal_motor_t *gimbal_motor);
static void gimbal_PID_clear(gimbal_PID_t *pid_clear);
static void calc_gimbal_cali(const gimbal_step_cali_t *gimbal_cali, uint16_t *yaw_offset, uint16_t *pitch_offset, fp32 *max_yaw, fp32 *min_yaw, fp32 *max_pitch, fp32 *min_pitch);
	
#if GIMBAL_TEST_MODE 
static void J_scope_gimbal_test(void);
#endif	

float yawANglePID[3] = {8.5f, 0, 0.9f};
float yawSpeedPID[3] = {9.0f, 0, 1};
float yaw2ANglePID[3] = {8.5f, 0, 0.9f};
float yaw2SpeedPID[3] = {9.0f, 0, 1};
float yaw2ECDPID[3]={0.05f,0.0f,0.01f};

float yaw2MotorPID[3]={460.0f,0.0f,50.0f};
//float Yaw2[3]={10.0f,0,0.1f};
float YawTemp = 0, PitchTemp = 0;
  float  yaw_can_send;
int16_t yaw_can_set_current = 0, pitch_can_set_current = 0,yaw2_can_set_current = 0;
 
uint16_t AUTO;
uint8_t PA_direction = 1;
fp32 add_Pitch = 500;
int sing_data = 0;
//fp32 yuyu;
float  pitch_can_send=0;
//float  yaw_can_send=0;
float  yaw2_can_send=0;

float AutoSpeed;
extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;
extern uint8_t Vision_state;
extern stage_remain_time_t stage_remain_time;

//云台数据结构	
gimbal_control_t gimbal_control;
gimbal_motor_t gimbal_yaw_motor;
gimbal_motor_t gimbal_yaw2_motor;
gimbal_behaviour_e gimbal_behaviour;
 
//遥控器数据结构
CAN_Send_t CANSendData;

fp32 add_yaw_angle = 0.0f;
fp32 add_pitch_angle = 0.0f;
fp32 add_yaw2_angle = 0.0f;

fp32 add_init_yaw_angle =  0.0f;
fp32 add_init_pitch_angle = 0.0f;
fp32 add_init_yaw2_angle =  0.0f;

fp32 yaw_angle_set = 0;

pid_type_def yaw_pid_angle ;
pid_type_def yaw_pid_speed ;
pid_type_def yaw2_pid_angle ;
pid_type_def yaw2_pid_speed ;
pid_type_def yaw2_ecd;
pid_type_def yaw2_motor;
//pid_type_def yaw2;

//uint16_t YU;
//*******************************//
	
uint8_t ceshi = 2;
	
//云台任务函数	
void gimbal_task(void const *pvParameters)	
{
	//延迟2毫秒，以便其他任务初始化
    vTaskDelay(GIMBAL_TASK_INIT_TIME);
	//初始化云台
    gimbal_init(&gimbal_control);
	//获取遥控器数据
//	CANSendData.RC = get_remote_control_point();
//	gimbal_control.gimbal_yaw2_motor.current_set = gimbal_control.gimbal_yaw2_motor.raw_cmd_current=500;
	//主任务循环
	while(1)
	{
		//获取云台模式
	    GetgimbalMode(); 
		//更新云台数据
		gimbal_feedback_update(&gimbal_control);
		//各种模式下数据的传输
		gimbal_mode_change_control_transit(&gimbal_control);

		
		//根据当前云台模式执行相应的操作
		switch(gimbal_behaviour)
		{
			//无力模式
			case GIMBAL_ZERO_FORCE :
				Gimbal_Zero_Force ();
			break;
			//初始模式
			case GIMBAL_INIT:
				Gimbal_Init();
			break;
			//校准模式
			case GIMBAL_CALI:
				Gimbal_Cali();
			break;
			//绝对角度控制
			case GIMBAL_ABSOLUTE_ANGLE:
			Gimbal_Absolute_Angle();
			break;
			case GIMBAL_VISION:
			Gimbal_Vision();
			break;
			case AUTO_AIM:
				Auto_Aim();
			break;

			default:
				Gimbal_Zero_Force();
			break;     				
		}	
		//引入一个小延迟，以控制任务执行的频率
	    vTaskDelay(GIMBAL_CONTROL_TIME);
	
#if YAW_TURN
        yaw_can_set_current = -gimbal_control.gimbal_yaw_motor.given_current;
#else
        yaw_can_set_current = gimbal_control.gimbal_yaw_motor.given_current;
#endif

//#if YAW2_TURN
//        yaw2_can_set_current = -gimbal_control.gimbal_yaw2_motor.given_current;
//#else
//        yaw2_can_set_current = gimbal_control.gimbal_yaw2_motor.given_current;
//#endif
		
#if PITCH_TURN
        pitch_can_set_current = -gimbal_control.gimbal_pitch_motor.given_current;
#else
        pitch_can_set_current = gimbal_control.gimbal_pitch_motor.given_current;
#endif
CAN_cmd_gimbal_3(gimbal_control.gimbal_yaw2_motor.given_current);		
#if INCLUDE_uxTaskGetStackHighWaterMark
        gimbal_high_water = uxTaskGetStackHighWaterMark(NULL);// 可选：跟踪任务的堆栈高水位标记
#endif
	
	}	

}	

int a=0;
int c=1;
void GetgimbalMode(void)
{
	static gimbal_behaviour_e last_behaviour_for_set = GIMBAL_ZERO_FORCE;
    gimbal_behaviour_e previous_behaviour = last_behaviour_for_set;

	if (gimbal_behaviour == GIMBAL_CALI && gimbal_control.gimbal_cali.step != GIMBAL_CALI_END_STEP)
    {
        return;
    }

    if ((gimbal_control.gimbal_cali.step == GIMBAL_CALI_START_STEP ||
				 gimbal_control.gimbal_cali.step == GIMBAL_CALI_PITCH_MIN_STEP ||
				 gimbal_control.gimbal_cali.step == GIMBAL_CALI_YAW_MAX_STEP ||
         gimbal_control.gimbal_cali.step == GIMBAL_CALI_YAW_MIN_STEP )
		&& !toe_is_error(DBUS_TOE))
    {
        gimbal_behaviour = GIMBAL_CALI;
        return;
    }

    if (gimbal_behaviour == GIMBAL_INIT)
    {
        static uint16_t init_time = 0;
        static uint16_t init_stop_time = 0;
        init_time++;
        
        if ((fabs(gimbal_control.gimbal_yaw_motor.relative_angle - INIT_YAW_SET) < GIMBAL_INIT_ANGLE_ERROR &&
            fabs(gimbal_control.gimbal_pitch_motor.absolute_angle - INIT_PITCH_SET) < GIMBAL_INIT_ANGLE_ERROR))
        {         
            if (init_stop_time < GIMBAL_INIT_STOP_TIME)
            {
                init_stop_time++;
            }
        }
        else
        {            
            if (init_time < GIMBAL_INIT_TIME)
            {
                init_time++;
            }
        }

        if (init_time < GIMBAL_INIT_TIME && init_stop_time < GIMBAL_INIT_STOP_TIME &&
            !switch_is_down(gimbal_control.gimbal_rc_ctrl->rc.s[RC_Right]) && !toe_is_error(DBUS_TOE))
        {
            return;
        }
        else
        {
            init_stop_time = 0;
            init_time = 0;
			a = 1;
        }
    }
	
	if(UseVision())
	{
		gimbal_behaviour = AUTO_AIM;  
	}
	 
//1左 0右
   else if (switch_is_down(gimbal_control.gimbal_rc_ctrl->rc.s[0])&&!switch_is_down(gimbal_control.gimbal_rc_ctrl->rc.s[1]) &&!UseVision())//右边下拨且左边不下拨，防止与校准冲突
    {
			if(AUTO==1)//外八开启
			{
				gimbal_behaviour =	GIMBAL_VISION;			
			}
			
			else 
			{
				gimbal_behaviour =	GIMBAL_ZERO_FORCE;			
			}
    }
	//左下右下：无力模式
   if (switch_is_down(gimbal_control.gimbal_rc_ctrl->rc.s[RC_Right])&&switch_is_down(gimbal_control.gimbal_rc_ctrl->rc.s[1]))
    {
        gimbal_behaviour = GIMBAL_ZERO_FORCE;

    }
	//左下右中：初始模式
	else if(switch_is_mid(gimbal_control.gimbal_rc_ctrl->rc.s[RC_Right])&&switch_is_down(gimbal_control.gimbal_rc_ctrl->rc.s[1]))
	{
		gimbal_behaviour=GIMBAL_ABSOLUTE_ANGLE;
	}	
//	//左下右中：绝对角度
//	else if(switch_is_mid(gimbal_control.gimbal_rc_ctrl->rc.s[RC_Right])&&switch_is_down(gimbal_control.gimbal_rc_ctrl->rc.s[1]))
//	{
//		gimbal_behaviour = GIMBAL_ABSOLUTE_ANGLE;
//	}
	//左中右中：绝对角度
		else if (((switch_is_mid(gimbal_control.gimbal_rc_ctrl->rc.s[RC_Right]) && switch_is_mid(gimbal_control.gimbal_rc_ctrl->rc.s[1]) && !UseVision())))
    {
        gimbal_behaviour = GIMBAL_ABSOLUTE_ANGLE;
    }
	//左上右中：绝对角度
    else if (switch_is_mid(gimbal_control.gimbal_rc_ctrl->rc.s[RC_Right]) && switch_is_up(gimbal_control.gimbal_rc_ctrl->rc.s[1])&&!UseVision())
    {
        gimbal_behaviour = GIMBAL_ABSOLUTE_ANGLE;
    }
//		else if (switch_is_mid(gimbal_control.gimbal_rc_ctrl->rc.s[RC_Right]) && switch_is_down(gimbal_control.gimbal_rc_ctrl->rc.s[1])&&!UseVision())
//    {
//        gimbal_behaviour = GIMBAL_ABSOLUTE_ANGLE;
//    }
	//右上：绝对角度
    else if(switch_is_up(gimbal_control.gimbal_rc_ctrl->rc.s[RC_Right])&&!UseVision())
    {
        gimbal_behaviour = GIMBAL_ABSOLUTE_ANGLE;
    }


	
	//遥控器错误处理    
    if( toe_is_error(DBUS_TOE))
    {
        gimbal_behaviour = GIMBAL_ZERO_FORCE;
    }

    {
        static gimbal_behaviour_e last_gimbal_behaviour = GIMBAL_ZERO_FORCE;
        if (last_gimbal_behaviour == GIMBAL_ZERO_FORCE && gimbal_behaviour != GIMBAL_ZERO_FORCE)
        {
            gimbal_behaviour = GIMBAL_INIT;
        }
        last_gimbal_behaviour = gimbal_behaviour;
    }
 
	 // sync setpoints when entering absolute mode to avoid jumping to the last saved pose
    if (gimbal_behaviour == GIMBAL_ABSOLUTE_ANGLE && previous_behaviour != GIMBAL_ABSOLUTE_ANGLE)
    {
        gimbal_control.gimbal_yaw_motor.absolute_angle_set = gimbal_control.gimbal_yaw_motor.absolute_angle;
        gimbal_control.gimbal_pitch_motor.absolute_angle_set = gimbal_control.gimbal_pitch_motor.absolute_angle;
    }

    last_behaviour_for_set = gimbal_behaviour;

}	

//云台初始化函数
static void gimbal_init(gimbal_control_t *init)
{
    /*PID DATA*/
    static const fp32 Pitch_speed_pid[3] = {PITCH_SPEED_PID_KP, PITCH_SPEED_PID_KI, PITCH_SPEED_PID_KD};
    static const fp32 Yaw_speed_pid[3] = {YAW_SPEED_PID_KP, YAW_SPEED_PID_KI, YAW_SPEED_PID_KD};
    static const fp32 Yaw2_speed_pid[3] = {YAW2_SPEED_PID_KP, YAW2_SPEED_PID_KI, YAW2_SPEED_PID_KD};
    static const fp32 Yaw_speed2_pid[3] = {YAW_SPEED2_PID_KP, YAW_SPEED2_PID_KI, YAW_SPEED2_PID_KD};
	static const fp32 Yaw_speed_pid_auto[3] = {YAW_SPEED_PID_KP_AUTO,YAW_SPEED_PID_KI_AUTO,YAW_SPEED_PID_KD_AUTO};
 
    gimbal_total_pid_clear(init);
    init->gimbal_yaw_motor.gimbal_motor_measure = get_yaw_gimbal_motor_measure_point();
    init->gimbal_pitch_motor.gimbal_motor_measure = get_pitch_gimbal_motor_measure_point();
	init->gimbal_yaw2_motor.gimbal_motor_measure = get_yaw2_gimbal_motor_measure_point();

	
    init->gimbal_INT_angle_point = get_INS_angle_point();
    init->gimbal_INT_gyro_point = get_gyro_data_point();
	PID_init(&yaw_pid_angle, POSITION_PID, yawANglePID, 20000, 0);  //1.8  0  1.5       
    PID_init(&yaw_pid_speed, POSITION_PID, yawSpeedPID,20000, 0); 
	PID_init(&yaw2_pid_angle, POSITION_PID, yaw2ANglePID, 20000, 0);  //1.8  0  1.5       
    PID_init(&yaw2_pid_speed, POSITION_PID, yaw2SpeedPID,20000, 0); 	 
//		PID_init(&yaw2_motor,PID_POSITION,yaw2MotorPID,10000,0);
//	PID_init(&yaw2_ecd,PID_POSITION,yaw2ECDPID,10,0);
//	PID_init(&yaw2_ecd,POSITION_PID,yaw2ECDPID,20000,0);

	//获取遥控器数据
	CANSendData.RC = get_remote_control_point();
	
    init->gimbal_rc_ctrl = get_remote_control_point();

    init->gimbal_pitch_motor.gimbal_motor_mode = GIMBAL_MOTOR_RAW;
    init->gimbal_yaw_motor.gimbal_motor_mode = GIMBAL_MOTOR_RAW;
    init->gimbal_yaw2_motor.gimbal_motor_mode = GIMBAL_MOTOR_RAW;
	
    init->gimbal_yaw_motor.gimbal_motor_mode = init->gimbal_yaw_motor.last_gimbal_motor_mode = GIMBAL_MOTOR_RAW;
    init->gimbal_pitch_motor.gimbal_motor_mode = init->gimbal_pitch_motor.last_gimbal_motor_mode = GIMBAL_MOTOR_RAW;
    init->gimbal_yaw2_motor.gimbal_motor_mode = init->gimbal_yaw2_motor.last_gimbal_motor_mode = GIMBAL_MOTOR_RAW;

    gimbal_PID_init(&init->gimbal_yaw_motor.gimbal_motor_absolute_angle_pid, YAW_GYRO_ABSOLUTE_PID_MAX_OUT, YAW_GYRO_ABSOLUTE_PID_MAX_IOUT, YAW_GYRO_ABSOLUTE_PID_KP, YAW_GYRO_ABSOLUTE_PID_KI, YAW_GYRO_ABSOLUTE_PID_KD);
    gimbal_PID_init(&init->gimbal_yaw_motor.gimbal_motor_relative_angle_pid, YAW_ENCODE_RELATIVE_PID_MAX_OUT, YAW_ENCODE_RELATIVE_PID_MAX_IOUT, YAW_ENCODE_RELATIVE_PID_KP, YAW_ENCODE_RELATIVE_PID_KI, YAW_ENCODE_RELATIVE_PID_KD);
	PID_init(&init->gimbal_yaw_motor.gimbal_motor_gyro_pid, PID_POSITION, Yaw_speed_pid, YAW_SPEED_PID_MAX_OUT, YAW_SPEED_PID_MAX_IOUT);
	PID_init(&init->gimbal_yaw_motor.gimbal_motor_gyro_pid2, PID_POSITION, Yaw_speed2_pid, YAW_SPEED2_PID_MAX_OUT, YAW_SPEED2_PID_MAX_IOUT);
	//yaw导航
	gimbal_PID_init(&init->gimbal_yaw_motor.gimbal_motor_absolute_angle_pid_auto,YAW_GYRO_ABSOLUTE_PID_MAX_OUT,YAW_GYRO_ABSOLUTE_PID_MAX_IOUT,YAW_GYRO_ABSOLUTE_PID_KP_AUTO,YAW_GYRO_ABSOLUTE_PID_KI_AUTO,YAW_GYRO_ABSOLUTE_PID_KD_AUTO);
	PID_init(&init->gimbal_yaw_motor.gimbal_motor_gyro_pid, PID_POSITION, Yaw_speed_pid_auto, YAW_SPEED_PID_MAX_OUT, YAW_SPEED_PID_MAX_IOUT);

//	PID_init(&init->gimbal_pitch_motor.gimbal_motor_lock_pid2,PID_POSITION, Yaw_lock_pid2, YAW_GYRO_LOCK_PID_MAX_OUT, YAW_GYRO_ABSOLUTE_PID_MAX_IOUT);

	gimbal_PID_init(&init->gimbal_pitch_motor.gimbal_motor_absolute_angle_pid, PITCH_GYRO_ABSOLUTE_PID_MAX_OUT, PITCH_GYRO_ABSOLUTE_PID_MAX_IOUT, PITCH_GYRO_ABSOLUTE_PID_KP, PITCH_GYRO_ABSOLUTE_PID_KI, PITCH_GYRO_ABSOLUTE_PID_KD);
    gimbal_PID_init(&init->gimbal_pitch_motor.gimbal_motor_relative_angle_pid, PITCH_ENCODE_RELATIVE_PID_MAX_OUT, PITCH_ENCODE_RELATIVE_PID_MAX_IOUT, PITCH_ENCODE_RELATIVE_PID_KP, PITCH_ENCODE_RELATIVE_PID_KI, PITCH_ENCODE_RELATIVE_PID_KD);
    PID_init(&init->gimbal_pitch_motor.gimbal_motor_gyro_pid, PID_POSITION, Pitch_speed_pid, PITCH_SPEED_PID_MAX_OUT, PITCH_SPEED_PID_MAX_IOUT);

	gimbal_PID_init(&init->gimbal_yaw2_motor.gimbal_motor_absolute_angle_pid, YAW_GYRO_ABSOLUTE_PID_MAX_OUT, YAW_GYRO_ABSOLUTE_PID_MAX_IOUT, YAW2_GYRO_ABSOLUTE_PID_KP, YAW2_GYRO_ABSOLUTE_PID_KI, YAW2_GYRO_ABSOLUTE_PID_KD);
    gimbal_PID_init(&init->gimbal_yaw2_motor.gimbal_motor_relative_angle_pid, YAW2_ENCODE_RELATIVE_PID_MAX_OUT, YAW2_ENCODE_RELATIVE_PID_MAX_IOUT, YAW2_ENCODE_RELATIVE_PID_KP, YAW2_ENCODE_RELATIVE_PID_KI, YAW2_ENCODE_RELATIVE_PID_KD);    
	PID_init(&init->gimbal_yaw2_motor.gimbal_motor_gyro_pid, PID_POSITION, Yaw2_speed_pid, YAW_SPEED_PID_MAX_OUT, YAW_SPEED_PID_MAX_IOUT);


    init->gimbal_yaw_motor.absolute_angle_set = init->gimbal_yaw_motor.absolute_angle;
    init->gimbal_yaw_motor.relative_angle_set = init->gimbal_yaw_motor.relative_angle;
    init->gimbal_yaw_motor.motor_gyro_set = init->gimbal_yaw_motor.motor_gyro;

    init->gimbal_pitch_motor.absolute_angle_set = init->gimbal_pitch_motor.absolute_angle;
	init->gimbal_pitch_motor.relative_angle_set = init->gimbal_pitch_motor.relative_angle;
    init->gimbal_pitch_motor.motor_gyro_set = init->gimbal_pitch_motor.motor_gyro;

	init->gimbal_yaw2_motor.absolute_angle_set = init->gimbal_yaw2_motor.absolute_angle;
    init->gimbal_yaw2_motor.relative_angle_set = init->gimbal_yaw2_motor.relative_angle;
    init->gimbal_yaw2_motor.motor_gyro_set = init->gimbal_yaw2_motor.motor_gyro;

}

//更新云台数据函数
//该函数从传感器（IMU 电机编码器）中读取原始数据，经过坐标变换和符号处理，转换为所需的绝对角度，相对角度和陀螺仪角速度
static void gimbal_feedback_update(gimbal_control_t *feedback_update)
{

    if (feedback_update == NULL)
    {
        return;
    }
		CANSendData.RC = get_remote_control_point();
				
	AUTO_Mode();
//直接读取IMU输出的俯仰角(INS_PITCH_ADDRESS_OFFSET指向欧拉角中的俯仰角),该角度相对于世界坐标系	
    feedback_update->gimbal_pitch_motor.absolute_angle = *(feedback_update->gimbal_INT_angle_point + INS_PITCH_ADDRESS_OFFSET);
//相对角度通过这个函数计算编码器与偏移的差,将电机编码器值转换为机械角度，并减去初始化时记录的偏移量，得到电机相对于初始位置的转角
#if PITCH_TURN
    feedback_update->gimbal_pitch_motor.relative_angle = -motor_ecd_to_angle_change(feedback_update->gimbal_pitch_motor.gimbal_motor_measure->ecd,
                                                                                    feedback_update->gimbal_pitch_motor.offset_ecd);
#else

    feedback_update->gimbal_pitch_motor.relative_angle = motor_ecd_to_angle_change(feedback_update->gimbal_pitch_motor.gimbal_motor_measure->ecd,
                                                                                   feedback_update->gimbal_pitch_motor.offset_ecd);
#endif
//俯仰电机的角速度为IMU的Y轴角速度
    feedback_update->gimbal_pitch_motor.motor_gyro = *(feedback_update->gimbal_INT_gyro_point + INS_GYRO_Y_ADDRESS_OFFSET);
//两个yaw轴电机的绝对角度都为IMU输出的偏航角(航向角)
    feedback_update->gimbal_yaw_motor.absolute_angle = *(feedback_update->gimbal_INT_angle_point + INS_YAW_ADDRESS_OFFSET);
	
	feedback_update->gimbal_yaw2_motor.absolute_angle = *(feedback_update->gimbal_INT_angle_point + INS_YAW_ADDRESS_OFFSET);


#if YAW_TURN
    feedback_update->gimbal_yaw_motor.relative_angle = -motor_ecd_to_angle_change(feedback_update->gimbal_yaw_motor.gimbal_motor_measure->ecd,
                                                                                  feedback_update->gimbal_yaw_motor.offset_ecd);
	feedback_update->gimbal_yaw2_motor.relative_angle = -motor_ecd_to_angle_change(feedback_update->gimbal_yaw2_motor.gimbal_motor_measure->ecd,
                                                                                  feedback_update->gimbal_yaw2_motor.offset_ecd);
#else
    feedback_update->gimbal_yaw_motor.relative_angle = motor_ecd_to_angle_change(feedback_update->gimbal_yaw_motor.gimbal_motor_measure->ecd,
                                                                                 feedback_update->gimbal_yaw_motor.offset_ecd);
	feedback_update->gimbal_yaw2_motor.relative_angle = motor_ecd_to_angle_change(feedback_update->gimbal_yaw2_motor.gimbal_motor_measure->ecd,
                                                                                 feedback_update->gimbal_yaw2_motor.offset_ecd);																			 
																				 
#endif
//机体坐标系转换为云台坐标系
    feedback_update->gimbal_yaw_motor.motor_gyro = arm_cos_f32(feedback_update->gimbal_pitch_motor.relative_angle) * (*(feedback_update->gimbal_INT_gyro_point + INS_GYRO_Z_ADDRESS_OFFSET)) - arm_sin_f32(feedback_update->gimbal_pitch_motor.relative_angle) * (*(feedback_update->gimbal_INT_gyro_point + INS_GYRO_X_ADDRESS_OFFSET));
    feedback_update->gimbal_yaw2_motor.motor_gyro = arm_cos_f32(feedback_update->gimbal_pitch_motor.relative_angle) * (*(feedback_update->gimbal_INT_gyro_point + INS_GYRO_Z_ADDRESS_OFFSET)) - arm_sin_f32(feedback_update->gimbal_pitch_motor.relative_angle) * (*(feedback_update->gimbal_INT_gyro_point + INS_GYRO_X_ADDRESS_OFFSET));

}
 
//云台无力模式函数
void Gimbal_Zero_Force(void)
{
     gimbal_control.gimbal_yaw_motor.gimbal_motor_mode = GIMBAL_MOTOR_RAW;
	 gimbal_control.gimbal_pitch_motor.gimbal_motor_mode = GIMBAL_MOTOR_RAW;
	 gimbal_control.gimbal_yaw2_motor.gimbal_motor_mode = GIMBAL_MOTOR_RAW;

	 add_yaw_angle = 0.0f;
	 add_pitch_angle = 0.0f;
	 add_yaw2_angle = 0.0f;

	 gimbal_control.gimbal_yaw_motor.raw_cmd_current = add_yaw_angle;
	 gimbal_control.gimbal_pitch_motor.raw_cmd_current = add_pitch_angle;
	 gimbal_control.gimbal_yaw2_motor.raw_cmd_current = add_yaw2_angle;

//将原始命令电流值赋给电流设置值,将电流设置值转换为整型后赋给最终给定电流
	 gimbal_control.gimbal_yaw_motor.current_set = gimbal_control.gimbal_yaw_motor.raw_cmd_current;
	 gimbal_control.gimbal_yaw_motor.given_current  = (int16_t)(gimbal_control.gimbal_yaw_motor.current_set);
	
	 gimbal_control.gimbal_yaw2_motor.current_set = gimbal_control.gimbal_yaw2_motor.raw_cmd_current;
	 gimbal_control.gimbal_yaw2_motor.given_current  = (int16_t)(gimbal_control.gimbal_yaw2_motor.current_set);
	
	 gimbal_control.gimbal_pitch_motor.current_set = gimbal_control.gimbal_yaw_motor.raw_cmd_current;
	 gimbal_control.gimbal_pitch_motor.given_current  = (int16_t)(gimbal_control.gimbal_yaw_motor.current_set);
	
}	
	

//云台初始化函数
 void Gimbal_Init(void)
{		
	gimbal_control.gimbal_yaw_motor.gimbal_motor_mode = GIMBAL_MOTOR_ENCONDE;  
    gimbal_control.gimbal_pitch_motor.gimbal_motor_mode = GIMBAL_MOTOR_ENCONDE;
	gimbal_control.gimbal_yaw2_motor.gimbal_motor_mode = GIMBAL_MOTOR_ENCONDE;  
		
	if (fabs(INIT_PITCH_SET - gimbal_control.gimbal_pitch_motor.absolute_angle) > GIMBAL_INIT_ANGLE_ERROR)
    {
        add_init_pitch_angle= (INIT_PITCH_SET - gimbal_control.gimbal_pitch_motor.absolute_angle) * GIMBAL_INIT_PITCH_SPEED;
        add_init_yaw_angle = 0.0f;
//        add_init_yaw2_angle = 0.0f;
		add_init_yaw2_angle = (INIT_YAW_SET - gimbal_control.gimbal_yaw2_motor.relative_angle) * GIMBAL_INIT_YAW_SPEED;

    }
    else
    {
        add_init_pitch_angle = (INIT_PITCH_SET - gimbal_control.gimbal_pitch_motor.absolute_angle) * GIMBAL_INIT_PITCH_SPEED;
//        add_init_yaw_angle = (INIT_YAW_SET - gimbal_control.gimbal_yaw_motor.relative_angle) * GIMBAL_INIT_YAW_SPEED;
        add_init_yaw_angle = 0.0f;		
        add_init_yaw2_angle = (INIT_YAW_SET - gimbal_control.gimbal_yaw2_motor.relative_angle) * GIMBAL_INIT_YAW_SPEED;
    }
		
    gimbal_control.gimbal_yaw_motor.relative_angle_set += add_init_yaw_angle;
	gimbal_control.gimbal_pitch_motor.relative_angle_set += add_init_pitch_angle;
	gimbal_control.gimbal_yaw2_motor.relative_angle_set += add_init_yaw2_angle;
	
	gimbal_control.gimbal_yaw_motor.motor_gyro_set= gimbal_PID_calc(&gimbal_control.gimbal_yaw_motor.gimbal_motor_relative_angle_pid,gimbal_control.gimbal_yaw_motor.relative_angle, gimbal_control.gimbal_yaw_motor.relative_angle_set, gimbal_control.gimbal_yaw_motor.motor_gyro);
    gimbal_control.gimbal_yaw_motor.current_set = PID_calc(&gimbal_control.gimbal_yaw_motor.gimbal_motor_gyro_pid, gimbal_control.gimbal_yaw_motor.motor_gyro, gimbal_control.gimbal_yaw_motor.motor_gyro_set);
//    gimbal_control.gimbal_yaw_motor.current_set = PID_calc(&gimbal_control.gimbal_yaw_motor.gimbal_motor_gyro_pid, gimbal_control.gimbal_yaw_motor.motor_gyro, gimbal_control.gimbal_yaw_motor.motor_gyro_set);
	gimbal_control.gimbal_yaw_motor.given_current = (int16_t)(gimbal_control.gimbal_yaw_motor.current_set);
		
	gimbal_control.gimbal_pitch_motor.motor_gyro_set= gimbal_PID_calc(&gimbal_control.gimbal_pitch_motor.gimbal_motor_relative_angle_pid,gimbal_control.gimbal_pitch_motor.relative_angle, gimbal_control.gimbal_pitch_motor.relative_angle_set, gimbal_control.gimbal_pitch_motor.motor_gyro);
    gimbal_control.gimbal_pitch_motor.current_set = PID_calc(&gimbal_control.gimbal_pitch_motor.gimbal_motor_gyro_pid, gimbal_control.gimbal_pitch_motor.motor_gyro, gimbal_control.gimbal_pitch_motor.motor_gyro_set);
    gimbal_control.gimbal_pitch_motor.given_current = (int16_t)(gimbal_control.gimbal_pitch_motor.current_set);
	
	gimbal_control.gimbal_yaw2_motor.motor_gyro_set= gimbal_PID_calc(&gimbal_control.gimbal_yaw2_motor.gimbal_motor_relative_angle_pid,gimbal_control.gimbal_yaw2_motor.relative_angle, gimbal_control.gimbal_yaw2_motor.relative_angle_set, gimbal_control.gimbal_yaw2_motor.motor_gyro);
    gimbal_control.gimbal_yaw2_motor.current_set = PID_calc(&gimbal_control.gimbal_yaw2_motor.gimbal_motor_gyro_pid, gimbal_control.gimbal_yaw2_motor.motor_gyro, gimbal_control.gimbal_yaw2_motor.motor_gyro_set);
    gimbal_control.gimbal_yaw2_motor.given_current = (int16_t)(gimbal_control.gimbal_yaw2_motor.current_set);
	
}


//云台校准函数
void Gimbal_Cali(void)
{
    gimbal_control.gimbal_yaw_motor.gimbal_motor_mode = GIMBAL_MOTOR_RAW;//原始电流控制模式
	gimbal_control.gimbal_pitch_motor.gimbal_motor_mode = GIMBAL_MOTOR_RAW;
	
	static uint16_t cali_time = 0;
   
	 if (gimbal_control.gimbal_cali.step == GIMBAL_CALI_PITCH_MAX_STEP)//pitch轴最大位置校准(设置pitch轴以特定速度向正方向运动，yaw轴保持不动)
    {
        add_pitch_angle = GIMBAL_CALI_MOTOR_SET;
        add_yaw_angle = 0;
		//该函数用于判断电机是否达到极限位置
        gimbal_cali_gyro_judge(gimbal_control.gimbal_pitch_motor.motor_gyro, cali_time, gimbal_control.gimbal_cali.max_pitch,
                               gimbal_control.gimbal_pitch_motor.absolute_angle, gimbal_control.gimbal_cali.max_pitch_ecd,
                               gimbal_control.gimbal_pitch_motor.gimbal_motor_measure->ecd, gimbal_control.gimbal_cali.step);
    }
		else if (gimbal_control.gimbal_cali.step == GIMBAL_CALI_PITCH_MIN_STEP)//pitch轴最小位置校准(设置pitch轴以特定速度向负方向运动,yaw轴保持不动)
    {
        add_pitch_angle = -GIMBAL_CALI_MOTOR_SET;
        add_yaw_angle = 0;

        gimbal_cali_gyro_judge(gimbal_control.gimbal_pitch_motor.motor_gyro, cali_time, gimbal_control.gimbal_cali.min_pitch,
                               gimbal_control.gimbal_pitch_motor.absolute_angle, gimbal_control.gimbal_cali.min_pitch_ecd,
                               gimbal_control.gimbal_pitch_motor.gimbal_motor_measure->ecd, gimbal_control.gimbal_cali.step);
    }
    else if (gimbal_control.gimbal_cali.step == GIMBAL_CALI_YAW_MAX_STEP)//yaw轴最大位置校准(设置yaw轴以特定速度向正方向运动，pitch轴保持不动)
    {
        add_pitch_angle = 0;
        add_yaw_angle = GIMBAL_CALI_MOTOR_SET;

        gimbal_cali_gyro_judge(gimbal_control.gimbal_yaw_motor.motor_gyro, cali_time, gimbal_control.gimbal_cali.max_yaw,
                               gimbal_control.gimbal_yaw_motor.absolute_angle, gimbal_control.gimbal_cali.max_yaw_ecd,
                               gimbal_control.gimbal_yaw_motor.gimbal_motor_measure->ecd, gimbal_control.gimbal_cali.step);
    }

    else if (gimbal_control.gimbal_cali.step == GIMBAL_CALI_YAW_MIN_STEP)//yaw轴最小位置校准(设置yaw轴以特定速度向负方向运动，pitch轴保持不动)
    {
        add_pitch_angle = 0;
        add_yaw_angle = -GIMBAL_CALI_MOTOR_SET;

        gimbal_cali_gyro_judge(gimbal_control.gimbal_yaw_motor.motor_gyro, cali_time, gimbal_control.gimbal_cali.min_yaw,
                               gimbal_control.gimbal_yaw_motor.absolute_angle, gimbal_control.gimbal_cali.min_yaw_ecd,
                               gimbal_control.gimbal_yaw_motor.gimbal_motor_measure->ecd, gimbal_control.gimbal_cali.step);
    }
    else if (gimbal_control.gimbal_cali.step == GIMBAL_CALI_END_STEP)
    {
        cali_time = 0; 
    }
		
	    gimbal_control.gimbal_yaw_motor.raw_cmd_current = add_yaw_angle;
		gimbal_control.gimbal_pitch_motor.raw_cmd_current = add_pitch_angle;
		
		gimbal_control.gimbal_yaw_motor.current_set = gimbal_control.gimbal_yaw_motor.raw_cmd_current;
        gimbal_control.gimbal_yaw_motor.given_current = (int16_t)(gimbal_control.gimbal_yaw_motor.current_set);
	  	
	    gimbal_control.gimbal_pitch_motor.current_set = gimbal_control.gimbal_pitch_motor.raw_cmd_current;
	    gimbal_control.gimbal_pitch_motor.given_current = (int16_t)(gimbal_control.gimbal_pitch_motor.current_set);

}	
 
uint16_t b;
fp32 diff=0.0f;
fp32 yaw_relative_angle=0.0f;
//static void gimbal_init_control(fp32 *yaw, fp32 *pitch, gimbal_control_t *gimbal_control_set)
//{
//if (yaw == NULL || pitch == NULL || gimbal_control_set == NULL)
//{
//	return;
//}
//	 static int16_t  pitch_channel = 0;
// rc_deadband_limit(gimbal_control_set->gimbal_rc_ctrl->rc.ch[PITCH_CHANNEL], pitch_channel, RC_DEADBAND);
////    if (fabs(INIT_PITCH_SET - gimbal_control_set->gimbal_pitch_motor.absolute_angle) > GIMBAL_INIT_ANGLE_ERROR)
////    {
////        *pitch = (INIT_PITCH_SET - gimbal_control_set->gimbal_pitch_motor.absolute_angle) * GIMBAL_INIT_PITCH_SPEED;
////        *yaw = 0.0f;
////    }
////    else
////    { 
//	*pitch =(INIT_PITCH_SET - gimbal_control_set->gimbal_pitch_motor.absolute_angle) * GIMBAL_INIT_PITCH_SPEED;
//	*yaw = (INIT_YAW_SET - gimbal_control_set->gimbal_yaw_motor.relative_angle) * GIMBAL_INIT_YAW_SPEED;
////    }
//}
fp32 add_absolute=4;
//云台绝对角度控制函数
void Gimbal_Absolute_Angle(void)
{
//	fp32 add_yaw_angle = 0.0f;
	fp32 add_pitch_angle = 0.0f;
	fp32 add_yaw2_angle = 0.0f;
	
	//目的是启用角度闭环控制
    gimbal_control.gimbal_yaw_motor.gimbal_motor_mode = GIMBAL_MOTOR_GYRO;
    gimbal_control.gimbal_pitch_motor.gimbal_motor_mode = GIMBAL_MOTOR_GYRO;
    gimbal_control.gimbal_yaw2_motor.gimbal_motor_mode = GIMBAL_MOTOR_GYRO;

	static int16_t yaw_channel = 0, pitch_channel = 0,b=0;
	static float Turn_back=0;
    rc_deadband_limit(gimbal_control.gimbal_rc_ctrl->rc.ch[YAW_CHANNEL], yaw_channel, RC_DEADBAND);
    rc_deadband_limit(gimbal_control.gimbal_rc_ctrl->rc.ch[PITCH_CHANNEL], pitch_channel, RC_DEADBAND);

	if(CANSendData.RC->key.v & GIMBAL_ROTATION_ANG&&b==0)
	{
	    Turn_back=0.025f;
		b=1;
	}
	//yaw.pitch的角度增量(将遥控器通道值和鼠标输入值乘以灵敏度系数，并加上回中速度)
//    add_yaw_angle = yaw_channel * YAW_RC_SEN +Turn_back;
    add_pitch_angle = pitch_channel * PITCH_RC_SEN ;
    add_yaw2_angle = yaw_channel * YAW_RC_SEN +Turn_back;
	
	b=0;
	Turn_back=0;
		
	static fp32 angle_set_yaw,angle_set_pitch,angle_set_yaw2;
	//	更新yaw2.pitch轴的绝对角度设定值
//    angle_set_yaw = gimbal_control.gimbal_yaw_motor.absolute_angle_set;
//    gimbal_control.gimbal_yaw_motor.absolute_angle_set = rad_format(angle_set_yaw + add_yaw_angle);
			
	angle_set_pitch = gimbal_control.gimbal_pitch_motor.absolute_angle_set;
    gimbal_control.gimbal_pitch_motor.absolute_angle_set = rad_format(angle_set_pitch + add_pitch_angle );
	
	angle_set_yaw2 = gimbal_control.gimbal_yaw2_motor.absolute_angle_set;
    gimbal_control.gimbal_yaw2_motor.absolute_angle_set = rad_format(angle_set_yaw2 + add_yaw2_angle);
	//确保pitch轴在最大和最小相对角度范围内
    if (gimbal_control.gimbal_pitch_motor.absolute_angle_set > gimbal_control.gimbal_pitch_motor.max_relative_angle)
    {
        gimbal_control.gimbal_pitch_motor.absolute_angle_set = gimbal_control.gimbal_pitch_motor.max_relative_angle;
    }
    else if (gimbal_control.gimbal_pitch_motor.absolute_angle_set < gimbal_control.gimbal_pitch_motor.min_relative_angle)
    {
        gimbal_control.gimbal_pitch_motor.absolute_angle_set = gimbal_control.gimbal_pitch_motor.min_relative_angle;
    }
////确保yaw2在一定范围内
//	if(gimbal_control.gimbal_yaw2_motor.absolute_angle_set>1.0f)
//	{
//		gimbal_control.gimbal_yaw2_motor.absolute_angle_set=1.0f;
//	}
//	else if(gimbal_control.gimbal_yaw2_motor.absolute_angle_set<-1.0f)
//	{
//		gimbal_control.gimbal_yaw2_motor.absolute_angle_set=-1.0f;
//	}	
////对yaw轴进行双环PID控制		
//	gimbal_control.gimbal_yaw_motor.motor_gyro_set = gimbal_PID_calc(&gimbal_control.gimbal_yaw_motor.gimbal_motor_absolute_angle_pid, gimbal_control.gimbal_yaw_motor.absolute_angle, gimbal_control.gimbal_yaw_motor.absolute_angle_set, gimbal_control.gimbal_yaw_motor.motor_gyro);//外环：位置环
//    gimbal_control.gimbal_yaw_motor.current_set = PID_calc(&gimbal_control.gimbal_yaw_motor.gimbal_motor_gyro_pid, gimbal_control.gimbal_yaw_motor.motor_gyro, gimbal_control.gimbal_yaw_motor.motor_gyro_set);//内环：速度环
//    gimbal_control.gimbal_yaw_motor.given_current = (int16_t)(gimbal_control.gimbal_yaw_motor.current_set);
//对pitch轴进行双环PID控制			
	gimbal_control.gimbal_pitch_motor.motor_gyro_set = gimbal_PID_calc(&gimbal_control.gimbal_pitch_motor.gimbal_motor_absolute_angle_pid, gimbal_control.gimbal_pitch_motor.absolute_angle, gimbal_control.gimbal_pitch_motor.absolute_angle_set, gimbal_control.gimbal_pitch_motor.motor_gyro);
    gimbal_control.gimbal_pitch_motor.current_set = PID_calc(&gimbal_control.gimbal_pitch_motor.gimbal_motor_gyro_pid, gimbal_control.gimbal_pitch_motor.motor_gyro, gimbal_control.gimbal_pitch_motor.motor_gyro_set);
    gimbal_control.gimbal_pitch_motor.given_current = (int16_t)(gimbal_control.gimbal_pitch_motor.current_set);
//对yaw2轴进行双环PID控制	
	gimbal_control.gimbal_yaw2_motor.motor_gyro_set = gimbal_PID_calc(&gimbal_control.gimbal_yaw2_motor.gimbal_motor_absolute_angle_pid, gimbal_control.gimbal_yaw2_motor.absolute_angle, gimbal_control.gimbal_yaw2_motor.absolute_angle_set, gimbal_control.gimbal_yaw2_motor.motor_gyro);//外环：位置环
    gimbal_control.gimbal_yaw2_motor.current_set = PID_calc(&gimbal_control.gimbal_yaw2_motor.gimbal_motor_gyro_pid, gimbal_control.gimbal_yaw2_motor.motor_gyro, gimbal_control.gimbal_yaw2_motor.motor_gyro_set);//内环：速度环
    gimbal_control.gimbal_yaw2_motor.given_current = (int16_t)(gimbal_control.gimbal_yaw2_motor.current_set);

////用相对角度消除yaw轴差距
//	diff=gimbal_control.gimbal_yaw_motor.relative_angle-gimbal_control.gimbal_yaw2_motor.relative_angle;
////	yaw_relative_angle=gimbal_control.gimbal_yaw_motor.relative_angle+diff;	
//	if(YAW2_MIN_ANGLE<gimbal_control.gimbal_yaw2_motor.absolute_angle&&gimbal_control.gimbal_yaw2_motor.absolute_angle<YAW2_MAX_ANGLE)
//	{		
//		gimbal_control.gimbal_yaw_motor.motor_gyro_set= gimbal_PID_calc(&gimbal_control.gimbal_yaw_motor.gimbal_motor_relative_angle_pid,gimbal_control.gimbal_yaw_motor.relative_angle,diff ,0);//外环：相对角度
//		gimbal_control.gimbal_yaw_motor.current_set = PID_calc(&gimbal_control.gimbal_yaw_motor.gimbal_motor_gyro_pid, gimbal_control.gimbal_yaw_motor.motor_gyro, gimbal_control.gimbal_yaw_motor.motor_gyro_set);//内环：角速度环 
//		gimbal_control.gimbal_yaw_motor.given_current = (int16_t)(gimbal_control.gimbal_yaw_motor.current_set);
//			 
//	}
//对yaw轴进行双环PID控制(跟随小yaw)	
	gimbal_control.gimbal_yaw_motor.motor_gyro_set = gimbal_PID_calc(&gimbal_control.gimbal_yaw_motor.gimbal_motor_absolute_angle_pid, gimbal_control.gimbal_yaw_motor.absolute_angle, gimbal_control.gimbal_yaw2_motor.absolute_angle_set, gimbal_control.gimbal_yaw_motor.motor_gyro);//外环：位置环
    gimbal_control.gimbal_yaw_motor.current_set = PID_calc(&gimbal_control.gimbal_yaw_motor.gimbal_motor_gyro_pid, gimbal_control.gimbal_yaw_motor.motor_gyro, gimbal_control.gimbal_yaw_motor.motor_gyro_set);//内环：速度环
   gimbal_control.gimbal_yaw_motor.given_current = (int16_t)(gimbal_control.gimbal_yaw_motor.current_set)+add_absolute*gimbal_control.gimbal_yaw_motor.gimbal_motor_measure->speed_rpm;
	
    
}	

fp32 yuyu;
//导航
void Gimbal_Vision(void)
{
	static fp32 angle_set;
	fp32 add_pitch_angle = 0.0f;
	
	if(Vision_state )
	{
		return;
	}
		{  
			//vision_stable_count = 0;
			sing_data=36864;					
			gimbal_control.gimbal_yaw_motor.gimbal_motor_mode = GIMBAL_MOTOR_GYRO;
			gimbal_control.gimbal_pitch_motor.gimbal_motor_mode = GIMBAL_MOTOR_ENCONDE;
		
		  //自动俯仰控制（抬头低头功能）
		 //低头 
			if(stage_remain_time.stage_remain_time<420&&stage_remain_time.stage_remain_time>=180)//前哨站未被摧毁
			{	
				if(PA_direction)
				{
						add_pitch_angle -= add_Pitch * PITCH_RC_SEN;
					yuyu-= add_Pitch * PITCH_RC_SEN;
						if(gimbal_control.gimbal_pitch_motor.relative_angle_set >= 0.0f)
						{
								PA_direction = 0;
						} 
				}
				//抬头
				else if(PA_direction == 0)
				{
						add_pitch_angle += add_Pitch * PITCH_RC_SEN;
						if(gimbal_control.gimbal_pitch_motor.relative_angle_set <= -0.55f)
						{
								PA_direction = 1;						
						}
				}
			}	
			if(stage_remain_time.stage_remain_time>0&&stage_remain_time.stage_remain_time<180)//前哨站被摧毁
			{	if(PA_direction)
				{
						add_pitch_angle -= add_Pitch * PITCH_RC_SEN;
					yuyu-= add_Pitch * PITCH_RC_SEN;
						if(gimbal_control.gimbal_pitch_motor.relative_angle_set >= 0.3f)
						{
								PA_direction = 0;
						} 
				}
				//抬头
				else if(PA_direction == 0)
				{
						add_pitch_angle += add_Pitch * PITCH_RC_SEN;
						if(gimbal_control.gimbal_pitch_motor.relative_angle_set <= -0.4f)
						{
								PA_direction = 1;						
						}
				}
			}
//			if(Refree_data.gimbal_state == 1)
//			{
				AutoSpeed = 400;
//			}
//			else
//			{
//				AutoSpeed = 0;
//			}									
			add_yaw_angle = AutoSpeed * YAW_RC_SEN - gimbal_control.gimbal_rc_ctrl->mouse.x * YAW_MOUSE_SEN;

			angle_set = gimbal_control.gimbal_yaw_motor.absolute_angle_set;
			gimbal_control.gimbal_yaw_motor.absolute_angle_set = rad_format(angle_set + add_yaw_angle);
			
			gimbal_control.gimbal_pitch_motor.relative_angle_set += add_pitch_angle;
			
			gimbal_control.gimbal_yaw_motor.motor_gyro_set = gimbal_PID_calc(&gimbal_control.gimbal_yaw_motor.gimbal_motor_absolute_angle_pid, gimbal_control.gimbal_yaw_motor.absolute_angle, gimbal_control.gimbal_yaw_motor.absolute_angle_set, gimbal_control.gimbal_yaw_motor.motor_gyro);
			gimbal_control.gimbal_yaw_motor.current_set = PID_calc(&gimbal_control.gimbal_yaw_motor.gimbal_motor_gyro_pid, gimbal_control.gimbal_yaw_motor.motor_gyro, gimbal_control.gimbal_yaw_motor.motor_gyro_set);
			gimbal_control.gimbal_yaw_motor.given_current = (int16_t)(gimbal_control.gimbal_yaw_motor.current_set);
			
//			gimbal_control.gimbal_yaw_motor.motor_gyro_set = gimbal_PID_calc(&gimbal_control.gimbal_yaw_motor.gimbal_motor_absolute_angle_pid_auto,gimbal_control.gimbal_yaw_motor.absolute_angle,gimbal_control.gimbal_yaw_motor.absolute_angle_set,gimbal_control.gimbal_yaw_motor.motor_gyro);
//			gimbal_control.gimbal_yaw_motor.current_set = PID_calc(&gimbal_control.gimbal_yaw_motor.gimbal_motor_gyro_pid_auto,gimbal_control.gimbal_yaw_motor.motor_gyro,gimbal_control.gimbal_yaw_motor.motor_gyro_set);
//			gimbal_control.gimbal_yaw_motor.given_current = (int16_t)(gimbal_control.gimbal_yaw_motor.current_set);
			
			gimbal_control.gimbal_pitch_motor.motor_gyro_set = gimbal_PID_calc(&gimbal_control.gimbal_pitch_motor.gimbal_motor_relative_angle_pid, gimbal_control.gimbal_pitch_motor.relative_angle, gimbal_control.gimbal_pitch_motor.relative_angle_set, gimbal_control.gimbal_pitch_motor.motor_gyro);
			gimbal_control.gimbal_pitch_motor.current_set = PID_calc(&gimbal_control.gimbal_pitch_motor.gimbal_motor_gyro_pid, gimbal_control.gimbal_pitch_motor.motor_gyro, gimbal_control.gimbal_pitch_motor.motor_gyro_set);
			gimbal_control.gimbal_pitch_motor.given_current = (int16_t)(gimbal_control.gimbal_pitch_motor.current_set);
				
			yaw2_ecd.out=PID_calc(&yaw2_ecd,gimbal_control.gimbal_yaw2_motor.gimbal_motor_measure->ecd,1084);
			yaw2_motor.out=PID_calc(&yaw2_motor,gimbal_control.gimbal_yaw2_motor.gimbal_motor_measure->speed_rpm,yaw2_ecd.out);
			gimbal_control.gimbal_yaw2_motor.current_set = yaw2_motor.out;
			gimbal_control.gimbal_yaw2_motor.given_current = (int16_t)gimbal_control.gimbal_yaw2_motor.current_set;
//	gimbal_control.gimbal_yaw_motor.motor_gyro_set = gimbal_PID_calc(&gimbal_control.gimbal_yaw_motor.gimbal_motor_absolute_angle_pid, gimbal_control.gimbal_yaw_motor.absolute_angle, gimbal_control.gimbal_yaw2_motor.absolute_angle_set, gimbal_control.gimbal_yaw_motor.motor_gyro);//外环：位置环
//    gimbal_control.gimbal_yaw_motor.current_set = PID_calc(&gimbal_control.gimbal_yaw_motor.gimbal_motor_gyro_pid, gimbal_control.gimbal_yaw_motor.motor_gyro, gimbal_control.gimbal_yaw_motor.motor_gyro_set);//内环：速度环
 //   gimbal_control.gimbal_yaw_motor.giv+en_current = (int16_t)(gimbal_control.gimbal_yaw_motor.current_set);


		}			
								
}
fp32 add_yaw1=200;
fp32 add_yaw2=0;
//自瞄
 void Auto_Aim(void)
{	
			sing_data = 0;
			gimbal_control.gimbal_yaw2_motor.gimbal_motor_mode = GIMBAL_MOTOR_VISION;
			gimbal_control.gimbal_pitch_motor.gimbal_motor_mode = GIMBAL_MOTOR_VISION;	
			gimbal_control.gimbal_yaw_motor.gimbal_motor_mode = GIMBAL_MOTOR_VISION;
//			gimbal_control.gimbal_pitch_motor.given_current = (int16_t)(gimbal_control.gimbal_pitch_motor.vision_current_set);
			gimbal_control.gimbal_pitch_motor.given_current = pitch_can_send;
			gimbal_control.gimbal_yaw2_motor.given_current = yaw2_can_send+gimbal_control.gimbal_yaw_motor.gimbal_motor_measure->speed_rpm* add_yaw2;
			gimbal_control.gimbal_yaw_motor.given_current = yaw_can_send+gimbal_control.gimbal_yaw_motor.gimbal_motor_measure->speed_rpm* add_yaw1;

	
	 
	
}

//编码器值转换为弧度函数 
static fp32 motor_ecd_to_angle_change(uint16_t ecd, uint16_t offset_ecd)
{
    int32_t relative_ecd = ecd - offset_ecd;
    if (relative_ecd > HALF_ECD_RANGE)
    {
        relative_ecd -= ECD_RANGE;
    }
    else if (relative_ecd < -HALF_ECD_RANGE)
    {
        relative_ecd += ECD_RANGE;
    }

    return relative_ecd * MOTOR_ECD_TO_RAD;
}

//云台控制模式切换时的过渡处理
static void gimbal_mode_change_control_transit(gimbal_control_t *gimbal_mode_change)
{
    if (gimbal_mode_change == NULL)
    {
        return;
    }
    if (gimbal_mode_change->gimbal_yaw_motor.last_gimbal_motor_mode != GIMBAL_MOTOR_RAW && gimbal_mode_change->gimbal_yaw_motor.gimbal_motor_mode == GIMBAL_MOTOR_RAW)//保持当前电流值，避免电流突变
    {
        gimbal_mode_change->gimbal_yaw_motor.raw_cmd_current = gimbal_mode_change->gimbal_yaw_motor.current_set = gimbal_mode_change->gimbal_yaw_motor.given_current;
    }
    else if (gimbal_mode_change->gimbal_yaw_motor.last_gimbal_motor_mode != GIMBAL_MOTOR_GYRO && gimbal_mode_change->gimbal_yaw_motor.gimbal_motor_mode == GIMBAL_MOTOR_GYRO)//将目标角度设置为当前角度，避免角度跳变
    {
        gimbal_mode_change->gimbal_yaw_motor.absolute_angle_set = gimbal_mode_change->gimbal_yaw_motor.absolute_angle;
    }
	else if (gimbal_mode_change->gimbal_yaw_motor.last_gimbal_motor_mode != GIMBAL_MOTOR_VISION && gimbal_mode_change->gimbal_yaw_motor.gimbal_motor_mode == GIMBAL_MOTOR_VISION)
    {
        gimbal_mode_change->gimbal_yaw_motor.absolute_angle_set = gimbal_mode_change->gimbal_yaw_motor.absolute_angle;
    }
		else if (gimbal_mode_change->gimbal_yaw_motor.last_gimbal_motor_mode != GIMBAL_MOTOR_ENCONDE && gimbal_mode_change->gimbal_yaw_motor.gimbal_motor_mode == GIMBAL_MOTOR_ENCONDE)
    {
        gimbal_mode_change->gimbal_yaw_motor.absolute_angle_set = gimbal_mode_change->gimbal_yaw_motor.absolute_angle;
    }
    gimbal_mode_change->gimbal_yaw_motor.last_gimbal_motor_mode = gimbal_mode_change->gimbal_yaw_motor.gimbal_motor_mode;

	
	if (gimbal_mode_change->gimbal_yaw2_motor.last_gimbal_motor_mode != GIMBAL_MOTOR_RAW && gimbal_mode_change->gimbal_yaw2_motor.gimbal_motor_mode == GIMBAL_MOTOR_RAW)//保持当前电流值，避免电流突变
    {
        gimbal_mode_change->gimbal_yaw2_motor.raw_cmd_current = gimbal_mode_change->gimbal_yaw2_motor.current_set = gimbal_mode_change->gimbal_yaw2_motor.given_current;
    }
    else if (gimbal_mode_change->gimbal_yaw2_motor.last_gimbal_motor_mode != GIMBAL_MOTOR_GYRO && gimbal_mode_change->gimbal_yaw2_motor.gimbal_motor_mode == GIMBAL_MOTOR_GYRO)//将目标角度设置为当前角度，避免角度跳变
    {
        gimbal_mode_change->gimbal_yaw2_motor.absolute_angle_set = gimbal_mode_change->gimbal_yaw2_motor.absolute_angle;
    }
	else if (gimbal_mode_change->gimbal_yaw2_motor.last_gimbal_motor_mode != GIMBAL_MOTOR_VISION && gimbal_mode_change->gimbal_yaw2_motor.gimbal_motor_mode == GIMBAL_MOTOR_VISION)
    {
        gimbal_mode_change->gimbal_yaw2_motor.absolute_angle_set = gimbal_mode_change->gimbal_yaw2_motor.absolute_angle;
    }
		else if (gimbal_mode_change->gimbal_yaw2_motor.last_gimbal_motor_mode != GIMBAL_MOTOR_ENCONDE && gimbal_mode_change->gimbal_yaw2_motor.gimbal_motor_mode == GIMBAL_MOTOR_ENCONDE)
    {
        gimbal_mode_change->gimbal_yaw2_motor.absolute_angle_set = gimbal_mode_change->gimbal_yaw2_motor.absolute_angle;
    }	
    gimbal_mode_change->gimbal_yaw2_motor.last_gimbal_motor_mode = gimbal_mode_change->gimbal_yaw2_motor.gimbal_motor_mode;
		
	
    if (gimbal_mode_change->gimbal_pitch_motor.last_gimbal_motor_mode != GIMBAL_MOTOR_RAW && gimbal_mode_change->gimbal_pitch_motor.gimbal_motor_mode == GIMBAL_MOTOR_RAW)
    {
        gimbal_mode_change->gimbal_pitch_motor.raw_cmd_current = gimbal_mode_change->gimbal_pitch_motor.current_set = gimbal_mode_change->gimbal_pitch_motor.given_current;
    }
    else if (gimbal_mode_change->gimbal_pitch_motor.last_gimbal_motor_mode != GIMBAL_MOTOR_GYRO && gimbal_mode_change->gimbal_pitch_motor.gimbal_motor_mode == GIMBAL_MOTOR_GYRO)
    {
        gimbal_mode_change->gimbal_pitch_motor.absolute_angle_set = gimbal_mode_change->gimbal_pitch_motor.absolute_angle;
    }
	else if (gimbal_mode_change->gimbal_pitch_motor.last_gimbal_motor_mode != GIMBAL_MOTOR_VISION && gimbal_mode_change->gimbal_pitch_motor.gimbal_motor_mode == GIMBAL_MOTOR_VISION)
    {
        gimbal_mode_change->gimbal_pitch_motor.absolute_angle_set = gimbal_mode_change->gimbal_pitch_motor.absolute_angle;
    }
		else if (gimbal_mode_change->gimbal_pitch_motor.last_gimbal_motor_mode != GIMBAL_MOTOR_ENCONDE && gimbal_mode_change->gimbal_pitch_motor.gimbal_motor_mode == GIMBAL_MOTOR_ENCONDE)
    {
//        gimbal_mode_change->gimbal_pitch_motor.absolute_angle_set = gimbal_mode_change->gimbal_pitch_motor.absolute_angle;
    }
    gimbal_mode_change->gimbal_pitch_motor.last_gimbal_motor_mode = gimbal_mode_change->gimbal_pitch_motor.gimbal_motor_mode;
}


#if GIMBAL_TEST_MODE
int32_t yaw_ins_int_1000, pitch_ins_int_1000;
int32_t yaw_ins_set_1000, pitch_ins_set_1000;
int32_t pitch_relative_set_1000, pitch_relative_angle_1000;
int32_t yaw_speed_int_1000, pitch_speed_int_1000;
int32_t yaw_speed_set_int_1000, pitch_speed_set_int_1000;
static void J_scope_gimbal_test(void)
{
    yaw_ins_int_1000 = (int32_t)(gimbal_control.gimbal_yaw_motor.absolute_angle * 1000);
    yaw_ins_set_1000 = (int32_t)(gimbal_control.gimbal_yaw_motor.absolute_angle_set * 1000);
    yaw_speed_int_1000 = (int32_t)(gimbal_control.gimbal_yaw_motor.motor_gyro * 1000);
    yaw_speed_set_int_1000 = (int32_t)(gimbal_control.gimbal_yaw_motor.motor_gyro_set * 1000);

    pitch_ins_int_1000 = (int32_t)(gimbal_control.gimbal_pitch_motor.absolute_angle * 1000);
    pitch_ins_set_1000 = (int32_t)(gimbal_control.gimbal_pitch_motor.absolute_angle_set * 1000);
    pitch_speed_int_1000 = (int32_t)(gimbal_control.gimbal_pitch_motor.motor_gyro * 1000);
    pitch_speed_set_int_1000 = (int32_t)(gimbal_control.gimbal_pitch_motor.motor_gyro_set * 1000);
    pitch_relative_angle_1000 = (int32_t)(gimbal_control.gimbal_pitch_motor.relative_angle * 1000);
    pitch_relative_set_1000 = (int32_t)(gimbal_control.gimbal_pitch_motor.relative_angle_set * 1000);
}

#endif

//设置校准参数(它接收一些参数，并将这些参数设置到全局结构体gimbal_control中对应的成员变量上)
void set_cali_gimbal_hook(const uint16_t yaw_offset, const uint16_t pitch_offset, const fp32 max_yaw, const fp32 min_yaw, const fp32 max_pitch, const fp32 min_pitch)
{
    gimbal_control.gimbal_yaw_motor.offset_ecd = yaw_offset;
    gimbal_control.gimbal_yaw_motor.max_relative_angle = max_yaw;
    gimbal_control.gimbal_yaw_motor.min_relative_angle = min_yaw;

    gimbal_control.gimbal_pitch_motor.offset_ecd = pitch_offset;
    gimbal_control.gimbal_pitch_motor.max_relative_angle = max_pitch;
    gimbal_control.gimbal_pitch_motor.min_relative_angle = min_pitch;
	
	gimbal_control.gimbal_yaw2_motor.offset_ecd = yaw_offset;
    gimbal_control.gimbal_yaw2_motor.max_relative_angle = 1.0f;//3.14;
    gimbal_control.gimbal_yaw2_motor.min_relative_angle = -1.0f;//-3.14;

}

//执行校准命令(云台校准命令的回调函数)
bool_t cmd_cali_gimbal_hook(uint16_t *yaw_offset, uint16_t *pitch_offset, fp32 *max_yaw, fp32 *min_yaw, fp32 *max_pitch, fp32 *min_pitch)
{
	//进入初始状态(记录当前值为初始值)
    if (gimbal_control.gimbal_cali.step == 0)
    {
        gimbal_control.gimbal_cali.step = GIMBAL_CALI_START_STEP;
        gimbal_control.gimbal_cali.max_pitch = gimbal_control.gimbal_pitch_motor.absolute_angle;//记录当前云台（pitch.yaw）的绝对角度和编码器值
        gimbal_control.gimbal_cali.max_pitch_ecd = gimbal_control.gimbal_pitch_motor.gimbal_motor_measure->ecd;
        gimbal_control.gimbal_cali.max_yaw = gimbal_control.gimbal_yaw_motor.absolute_angle;
        gimbal_control.gimbal_cali.max_yaw_ecd = gimbal_control.gimbal_yaw_motor.gimbal_motor_measure->ecd;
        gimbal_control.gimbal_cali.min_pitch = gimbal_control.gimbal_pitch_motor.absolute_angle;
        gimbal_control.gimbal_cali.min_pitch_ecd = gimbal_control.gimbal_pitch_motor.gimbal_motor_measure->ecd;
        gimbal_control.gimbal_cali.min_yaw = gimbal_control.gimbal_yaw_motor.absolute_angle;
        gimbal_control.gimbal_cali.min_yaw_ecd = gimbal_control.gimbal_yaw_motor.gimbal_motor_measure->ecd;
        return 0;
    }
	//进入结束状态
    else if (gimbal_control.gimbal_cali.step == GIMBAL_CALI_END_STEP)
    {
        calc_gimbal_cali(&gimbal_control.gimbal_cali, yaw_offset, pitch_offset, max_yaw, min_yaw, max_pitch, min_pitch);
        (*max_yaw) -= GIMBAL_CALI_REDUNDANT_ANGLE;//对计算得到的yaw.pitch轴角度范围添加安全冗余,防止云台运动到机械极限位置，保护机械结构
        (*min_yaw) += GIMBAL_CALI_REDUNDANT_ANGLE;
        (*max_pitch) -= GIMBAL_CALI_REDUNDANT_ANGLE;
        (*min_pitch) += GIMBAL_CALI_REDUNDANT_ANGLE;
        gimbal_control.gimbal_yaw_motor.offset_ecd = *yaw_offset;//将计算得到的yaw.pitch轴参数应用到电机控制结构
        gimbal_control.gimbal_yaw_motor.max_relative_angle = *max_yaw;
        gimbal_control.gimbal_yaw_motor.min_relative_angle = *min_yaw;
        gimbal_control.gimbal_pitch_motor.offset_ecd = *pitch_offset;
        gimbal_control.gimbal_pitch_motor.max_relative_angle = *max_pitch;
        gimbal_control.gimbal_pitch_motor.min_relative_angle = *min_pitch;
		gimbal_control.gimbal_yaw2_motor.offset_ecd = *yaw_offset;//将计算得到的yaw.pitch轴参数应用到电机控制结构
        gimbal_control.gimbal_yaw2_motor.max_relative_angle = *max_yaw;
        gimbal_control.gimbal_yaw2_motor.min_relative_angle = *min_yaw;
        gimbal_control.gimbal_cali.step = 0;
        return 1;
    }
    else
    {
        return 0;
    }
}
//1左 0右


bool_t UseVision(void)
{
	if(Vision_state )
	{
	return 1;
	}
		else
		{
		return 0;
		}
}
//计算校准参数(根据记录的最大和最小编码器值以及对应的角度，计算出编码器的中位点（零点）和相对角度范围)
static void calc_gimbal_cali(const gimbal_step_cali_t *gimbal_cali, uint16_t *yaw_offset, uint16_t *pitch_offset, fp32 *max_yaw, fp32 *min_yaw, fp32 *max_pitch, fp32 *min_pitch)
{
    if (gimbal_cali == NULL || yaw_offset == NULL || pitch_offset == NULL || max_yaw == NULL || min_yaw == NULL || max_pitch == NULL || min_pitch == NULL)
    {
        return;
    }

    int16_t temp_max_ecd = 0, temp_min_ecd = 0, temp_ecd = 0;

#if YAW_TURN
    temp_ecd = gimbal_cali->min_yaw_ecd - gimbal_cali->max_yaw_ecd;

    if (temp_ecd < 0)
    {
        temp_ecd += ecd_range;
    }
    temp_ecd = gimbal_cali->max_yaw_ecd + (temp_ecd / 2);

    ecd_format(temp_ecd);
    *yaw_offset = temp_ecd;
    *max_yaw = -motor_ecd_to_angle_change(gimbal_cali->max_yaw_ecd, *yaw_offset);//由于电机转向配置，角度值需要取反
    *min_yaw = -motor_ecd_to_angle_change(gimbal_cali->min_yaw_ecd, *yaw_offset);

#else
//如果YAW_TURN宏未定义，执行逆时针转向的计算逻辑
    temp_ecd = gimbal_cali->max_yaw_ecd - gimbal_cali->min_yaw_ecd;

    if (temp_ecd < 0)
    {
        temp_ecd += ECD_RANGE;
    }
    temp_ecd = gimbal_cali->max_yaw_ecd - (temp_ecd / 2);//计算编码器中点（偏移量）

    ecd_format(temp_ecd);//格式化编码器值，确保在有效范围内
    *yaw_offset = temp_ecd;//设置yaw轴偏移量
    *max_yaw = motor_ecd_to_angle_change(gimbal_cali->max_yaw_ecd, *yaw_offset);//计算相对于偏移量的最大和最小角度
    *min_yaw = motor_ecd_to_angle_change(gimbal_cali->min_yaw_ecd, *yaw_offset);

#endif

#if PITCH_TURN//如果PITCH_TURN宏已定义，执行顺时针转向的计算逻辑

    temp_ecd = (int16_t)(gimbal_cali->max_pitch / MOTOR_ECD_TO_RAD);
    temp_max_ecd = gimbal_cali->max_pitch_ecd + temp_ecd;
    temp_ecd = (int16_t)(gimbal_cali->min_pitch / MOTOR_ECD_TO_RAD);
    temp_min_ecd = gimbal_cali->min_pitch_ecd + temp_ecd;

    ecd_format(temp_max_ecd);
    ecd_format(temp_min_ecd);

    temp_ecd = temp_max_ecd - temp_min_ecd;

    if (temp_ecd > HALF_ECD_RANGE)
    {
        temp_ecd -= ECD_RANGE;
    }
    else if (temp_ecd < -HALF_ECD_RANGE)
    {
        temp_ecd += ECD_RANGE;
    }

    if (temp_max_ecd > temp_min_ecd)
    {
        temp_min_ecd += ECD_RANGE;
    }

    temp_ecd = temp_max_ecd - temp_ecd / 2;

    ecd_format(temp_ecd);

    *pitch_offset = temp_ecd;

    *max_pitch = -motor_ecd_to_angle_change(gimbal_cali->max_pitch_ecd, *pitch_offset);
    *min_pitch = -motor_ecd_to_angle_change(gimbal_cali->min_pitch_ecd, *pitch_offset);

#else
    temp_ecd = (int16_t)(gimbal_cali->max_pitch / MOTOR_ECD_TO_RAD);
    temp_max_ecd = gimbal_cali->max_pitch_ecd - temp_ecd;
    temp_ecd = (int16_t)(gimbal_cali->min_pitch / MOTOR_ECD_TO_RAD);
    temp_min_ecd = gimbal_cali->min_pitch_ecd - temp_ecd;

    ecd_format(temp_max_ecd);
    ecd_format(temp_min_ecd);

    temp_ecd = temp_max_ecd - temp_min_ecd;

    if (temp_ecd > HALF_ECD_RANGE)
    {
        temp_ecd -= ECD_RANGE;
    }
    else if (temp_ecd < -HALF_ECD_RANGE)
    {
        temp_ecd += ECD_RANGE;
    }

    temp_ecd = temp_max_ecd - temp_ecd / 2;

    ecd_format(temp_ecd);

    *pitch_offset = temp_ecd;

    *max_pitch = motor_ecd_to_angle_change(gimbal_cali->max_pitch_ecd, *pitch_offset);
    *min_pitch = motor_ecd_to_angle_change(gimbal_cali->min_pitch_ecd, *pitch_offset);
#endif
}
void AUTO_Mode(void)
{
		if(CANSendData.RC->rc.ch[0] > 500&&CANSendData.RC->rc.ch[2] <-500)
		{
			AUTO=1;
		}

			else if((CANSendData.RC->rc.ch[0] <-500&&CANSendData.RC->rc.ch[2] >500)||(CANSendData.RC->rc.s[0] != 2))
		{
			AUTO=0;
		}
}

//云台PID初始化函数
void gimbal_PID_init(gimbal_PID_t *pid, fp32 maxout, fp32 max_iout, fp32 kp, fp32 ki, fp32 kd)
{
    if (pid == NULL)
    {
        return;
    }
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;

    pid->err = 0.0f;
    pid->get = 0.0f;

    pid->max_iout = max_iout;
    pid->max_out = maxout;
}

//云台PID计算函数
fp32 gimbal_PID_calc(gimbal_PID_t *pid, fp32 get, fp32 set, fp32 error_delta)
{
    fp32 err;
    if (pid == NULL)
    {
        return 0.0f;
    }
    pid->get = get;
    pid->set = set;

    err = set - get;
    pid->err = rad_format(err);
    pid->Pout = pid->kp * pid->err;
    pid->Iout += pid->ki * pid->err;
    pid->Dout = pid->kd * error_delta;
    abs_limit(&pid->Iout, pid->max_iout);
    pid->out = pid->Pout + pid->Iout + pid->Dout;
    abs_limit(&pid->out, pid->max_out);
    return pid->out;
}

//云台清除PID数据函数
static void gimbal_PID_clear(gimbal_PID_t *gimbal_pid_clear)
{
    if (gimbal_pid_clear == NULL)
    {
        return;
    }
    gimbal_pid_clear->err = gimbal_pid_clear->set = gimbal_pid_clear->get = 0.0f;
    gimbal_pid_clear->out = gimbal_pid_clear->Pout = gimbal_pid_clear->Iout = gimbal_pid_clear->Dout = 0.0f;
}

//返回yaw轴电机数据的指针
const gimbal_motor_t *get_yaw_motor_point(void)
{
    return &gimbal_control.gimbal_yaw_motor;
}

const gimbal_motor_t *get_yaw2_motor_point(void)
{
    return &gimbal_control.gimbal_yaw2_motor;
}
//返回pitch轴电机数据的指针
const gimbal_motor_t *get_pitch_motor_point(void)
{
    return &gimbal_control.gimbal_pitch_motor;
}
//返回云台数据结构的指针
gimbal_control_t *get_gimlal_data(void)
{
    return &gimbal_control;
}


