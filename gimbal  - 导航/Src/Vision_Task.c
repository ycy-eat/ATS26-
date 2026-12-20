#include "Vision_Task.h"
#include "my_pid.h"
#include "SolveTrajectory.h"
#include "Vision.h"
#include "usb_task.h"
#include "bsp_pid.h"

//#include "CAN_receive.h"
extern gimbal_control_t gimbal_control;
extern float add_angle;
uint8_t shoot_control;
//outpost_data_t outpost_data;
VisionData_t VisionData;
extern  SolveTrajectoryParams st;
static float PitchANglePID[3] = { 20.0, 0.1, 0.18};//16，0，0
static float PitchSpeedPID[3] = {10000.0f, 0.4, 0.8};//11000，0，100
fp32 add_angle = 0;
static float YawANglePID[3] = {10, 0.0, 0};//35 0 0.02//25 0 0.022//18//10 0 0.3
static float YawSpeedPID[3] = {11500.0, 0, 150};//13500 0.01 320//12000 0 300//11500 0 110
//static float YawANglePID[3] = {0, 0.0, 0};//35 0 0.02//25 0 0.022//18//10 0 0.3
//static float YawSpeedPID[3] = {.0, 0, 0};//13500 0.01 320//12000 0 300//11500 0 110
void VisionPIDInit(void); 
extern float allow_fire_ang_max, allow_fire_ang_min;
extern uint8_t armor_choose;
float ff_yaw_init = 500.0f;
float ff_pitch_init = 0.0f;
Feedforward_t feedforward_yaw;
Feedforward_t feedforward_pitch;
extern float forwardfeed(float in);
extern float forwardfeed_p(float in);
TickType_t execution_time;
uint8_t Vision_state = 0;
pid_type_def VisionPitchSpeedPID;
 gimbal_PID_t VisionPitchAnglePID, VisionYawAnglePID;
extern MotionPredictor pred_st;
// pid_type_def VisionPitchAnglePID, VisionYawAnglePID;
pid_type_def VisionYawSpeedPID;
void Vision_task(void const *pvParameters)
{
//	const TickType_t xFrequency = pdMS_TO_TICKS(20);
//	vTaskDelay(201);
	TickType_t start_time;
	TickType_t end_time;
	VisionPIDInit();
	Vision_init();
	Feedforward_Init(&feedforward_yaw,ff_yaw_init);
	Feedforward_Init(&feedforward_pitch,ff_pitch_init);
	while (1)
	{
		
		Vision_state = ReceivedPacketVision.state;
		start_time=	xTaskGetTickCount();
    AutoDataUpdate();  // 视觉控制云台
		end_time=xTaskGetTickCount();
	  execution_time = end_time - start_time;
		vTaskDelay(1);
		

		
	}
}
 
float SetYaw = 0, SetPitch = 0;
int Off_Vision;
uint16_t Red_outpost_HP=0,Blue_outpost_HP=0;
// int sing_data;
void AutoDataUpdate(void)
{

  VisionData.get_angle_point = get_INS_angle_point();
	VisionData.get_gyro_point  = get_gyro_data_point();
	VisionData.RcCtrl          = get_remote_control_point();
	VisionData.GetGimbalData = get_gimlal_data();


	Vision_shoot_control();
			if(abs(gimbal_control.gimbal_yaw_motor.gimbal_motor_measure->speed_rpm) >= 85)
		{
			add_angle = -0.12;
		}
		else
			add_angle = 0;	
			if(UseVision())
				{		
 //&&((Refree_data.Vision_ID == 0&&shoot_data.red_outpost_HP==0)||(shoot_data.ID == 1&&shoot_data.blue_outpost_HP==0))))	
					{
 						autoSolveTrajectory(&VisionData.GetGimbalData->gimbal_pitch_motor.absolute_angle_set, &VisionData.GetGimbalData->gimbal_yaw_motor.absolute_angle_set ,&aim_x, &aim_y, &aim_z);
						VisionData.GetGimbalData->gimbal_pitch_motor.motor_gyro_set = gimbal_PID_calc(&VisionPitchAnglePID, VisionData.GetGimbalData->gimbal_pitch_motor.absolute_angle, VisionData.GetGimbalData->gimbal_pitch_motor.absolute_angle_set, VisionData.GetGimbalData->gimbal_pitch_motor.motor_gyro);
						PID_calc(&VisionPitchSpeedPID, VisionData.GetGimbalData->gimbal_pitch_motor.motor_gyro, VisionData.GetGimbalData->gimbal_pitch_motor.motor_gyro_set);//7500
						VisionData.GetGimbalData->gimbal_yaw_motor.motor_gyro_set = gimbal_PID_calc(&VisionYawAnglePID, VisionData.GetGimbalData->gimbal_yaw_motor.absolute_angle, VisionData.GetGimbalData->gimbal_yaw_motor.absolute_angle_set, VisionData.GetGimbalData->gimbal_yaw_motor.motor_gyro);
						PID_calc(&VisionYawSpeedPID, VisionData.GetGimbalData->gimbal_yaw_motor.motor_gyro, VisionData.GetGimbalData->gimbal_yaw_motor.motor_gyro_set);
					} 
					{
						Off_Vision++;
					}
		if(Off_Vision >= 40)
			{
				Follow_Vision = 0;		 
				Off_Vision = 0;
			}	

				
//		VisionData.GetGimbalData->gimbal_pitch_motor.vision_current_set = (int16_t)VisionPitchSpeedPID.out + Feedforward_Update(&feedforward_pitch ,VisionData.GetGimbalData->gimbal_pitch_motor.absolute_angle_set);//+ forwardfeed_p(VisionData.GetGimbalData->gimbal_pitch_motor.absolute_angle_set);
		VisionData.GetGimbalData->gimbal_pitch_motor.vision_current_set = (int16_t)VisionPitchSpeedPID.out;
		VisionData.GetGimbalData->gimbal_yaw_motor.vision_current_set = (int16_t)VisionYawSpeedPID.out + Feedforward_Update(&feedforward_yaw , VisionData.GetGimbalData->gimbal_yaw_motor.absolute_angle_set);
		if(VisionData.GetGimbalData->gimbal_yaw_motor.vision_current_set >= 28000)
			VisionData.GetGimbalData->gimbal_yaw_motor.vision_current_set = 28000;

		}
}

void VisionPIDInit(void)
{
	gimbal_PID_init(&VisionPitchAnglePID, 15.0, 0, PitchANglePID[0], PitchANglePID[1], PitchANglePID[2]);
	PID_init(&VisionPitchSpeedPID, PID_POSITION, PitchSpeedPID, 25000.0f, 5000.0f);
	gimbal_PID_init(&VisionYawAnglePID, 30.0, 0, YawANglePID[0], YawANglePID[1], YawANglePID[2]);
	PID_init(&VisionYawSpeedPID, PID_POSITION, YawSpeedPID, 25000.0f, 5000.0f);
}

	float pitch_range,yaw_range;
//void Vision_shoot_control(void)
//{
//	 	pitch_range=get_delta_ang_pi(VisionData.GetGimbalData->gimbal_pitch_motor.absolute_angle_set,SendPacketVision.pitch);
//	  yaw_range=get_delta_ang_pi(VisionData.GetGimbalData->gimbal_yaw_motor.absolute_angle_set,SendPacketVision.yaw);
//	
////  if( yaw_range<allow_fire_ang_max &&yaw_range>allow_fire_ang_min && (ReceivedPacketVision.state==1)&&armor_choose ==1)
////	{
////	   shoot_control=1;
////		
////	}
////	else
////	{
////	 shoot_control=0;
////	}
//	
//    float lower_bound = pred_st.filtered_yaw + allow_fire_ang_min; // 负偏移 -> 左边界
//    float upper_bound = pred_st.filtered_yaw + allow_fire_ang_max; // 正偏移 -> 右边界
//    if (lower_bound <= upper_bound) {
//        shoot_control = (SendPacketVision.yaw >= lower_bound && SendPacketVision.yaw <= upper_bound) ? 1 : 0;
//    } else {
//        shoot_control = (SendPacketVision.yaw <= lower_bound || SendPacketVision.yaw >= upper_bound) ? 1 : 0;
//    }
//	
//	
//}

void Vision_shoot_control(void)
{
  pitch_range = get_delta_ang_pi( VisionData.GetGimbalData->gimbal_pitch_motor.absolute_angle_set,SendPacketVision.pitch);
  yaw_range  = get_delta_ang_pi(VisionData.GetGimbalData->gimbal_yaw_motor.absolute_angle_set,SendPacketVision.yaw );
	
if((yaw_range < 0.05f) &&(ReceivedPacketVision.state == 1) &&(armor_choose==1))
   {
      shoot_control=1;
   }
else{
      shoot_control=0;
    }	

}