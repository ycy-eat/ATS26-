#ifndef CAN_RECEIVE_H
#define CAN_RECEIVE_H
#include "main.h"
#include "struct_typedef.h"
#include "usb_task.h"
#define BOARD_CAN hcan1
// #define Yaw_CAN hcan1
#define Gimbal_CAN hcan1
#define SHOOT_CAN hcan2

/* CAN send and receive ID */
typedef enum
{
  CAN_GIMBAL_ALL_ID = 0x1FF,
  CAN_SHOOT_ALL_ID = 0x200,
  /*can1*/

	CAN_GM6020_YAW_ID = 0x205,
	CAN_GM6020_PITCH_ID = 0x206,
	CAN_GM3508_RIGHT_FIRE_ID = 0x204,
  CAN_GM3508_LEFT_FIRE_ID = 0x203,
  CAN_GM2006_AMMUNITION_BOOSTER_ID = 0x201, 

  /*can2*/  
	CAN_Board_ID = 0x111,
	CAN_Board2_ID = 0x112,
  CAN_Board3_ID	= 0x113,
	CAN_Board4_ID = 0x114 ,
	CAN_Board5_ID = 0x115,
	CAN_Board6_ID=0x116,
	CAN_Board7_ID = 0x301,
	CAN_Board8_ID = 0x118,
	CAN_Board9_ID = 0x119,

} can_msg_id_e;

// rm motor data
typedef struct
{
  uint16_t ecd;
  int16_t speed_rpm;
  int16_t given_current;
  uint8_t temperate;
  int16_t last_ecd;
  int32_t total_angle;
  int32_t round_cnt;
} motor_measure_t;

//typedef struct
//{
//  uint16_t shooter_17mm_1_barrel_heat;
//	uint8_t ID;
//	uint16_t red_outpost_HP;
//	uint16_t blue_outpost_HP;	
//  uint8_t launching_frequency;
//  uint16_t projectile_allowance_17mm;
//	uint8_t ad_YN;
//}shoot_data_t;

//typedef struct
//{
//	uint16_t red_outpost_HP;
//	uint16_t blue_outpost_HP;	
//}outpost_data_t;


typedef union
{
  uint8_t byte[4];
  float f_data;
} CharUFloat_t;


typedef struct
{
    uint8_t vision_state;

} vision_state_t;

#define MOTOR1  0x04   //1电机ID
#define MOTOR2  0x02   //2电机ID
#define MOTOR3  0x01  //3电机ID
#define P_MIN   -12.5  //位置最小值
#define P_MAX   12.5   //位置最大值
#define V_MIN   -45    //速度最小值
#define V_MAX   45     //速度最大值
#define KP_MIN  0      //Kp最小值
#define KP_MAX  500    //Kp最大值
#define KD_MIN  0      //Kd最小值
#define KD_MAX  5      //Kd最大值
#define T_MIN   -18    //转矩最大值
#define T_MAX   18     //转矩最小值
typedef struct
{
  int16_t gimbal_angle;
  uint16_t yaw_ecd;
  struct
  {
    int16_t ch[5];
    char s[2];
  } rc;
  struct
  {
    uint16_t v;
  } key;

} Rcdata_t;
//电机结构体
typedef struct
{
  int p_int;
  int v_int;
  int t_int;
  int position;
  int velocity;
  int torque;
}Motor_t;
//发送包
typedef struct
{
	CAN_TxHeaderTypeDef hdr;
	uint8_t payload[8];
}CAN_TxPacketTypeDef;
//接收包
typedef struct
{
	CAN_RxHeaderTypeDef hdr;
	uint8_t payload[8];
}CAN_RxPacketTypeDef;



extern const motor_measure_t *get_yaw_gimbal_motor_measure_point(void);
extern const motor_measure_t *get_pitch_gimbal_motor_measure_point(void);
extern const motor_measure_t *get_shoot_trigger_measure_point(void);
extern const motor_measure_t *get_shoot_fire_left_point(void);
extern const motor_measure_t *get_shoot_fire_right_point(void);
extern void CAN_CmdShoot(int16_t right, int16_t left, int16_t Trigger,int16_t A);
extern void CAN_CmdBoard(int16_t RC_CH1, int16_t RC_CH2, int16_t RC_CH3, uint8_t S_Left, uint8_t S_Right);
extern void CAN_CmdBoard2(int16_t RC_CH5, int16_t key, uint16_t gimbal_angle, uint16_t yaw_ecd);
extern void CAN_CmdBoard3(ReceiveDataRobotCmd_s *RECEIVE_ROBOT_CMD_DATA , uint8_t hurting);
extern void CAN_cmd_gimbal( int16_t pitch);
extern void CAN_CmdGimbal(int16_t motor1,int16_t motor2);
extern const motor_measure_t *get_yaw2_gimbal_motor_measure_point(void);
extern motor_measure_t ShootMotor[3];
extern motor_measure_t GimbalMotor[2];
extern motor_measure_t MOTOR_YAW2;
extern  Motor_t MOTOR1_t, MOTOR2_t, MOTOR3_t;
extern void PosSpeed_CtrlMotor(CAN_HandleTypeDef* hcan, uint16_t ID, float _pos, float _vel);
extern void Enable_CtrlMotor(CAN_HandleTypeDef* hcan,uint8_t ID, uint8_t data0, uint8_t data1,uint8_t data2, uint8_t data3, uint8_t data4,uint8_t data5,uint8_t data6,uint8_t data7);
extern void MIT_CtrlMotor(CAN_HandleTypeDef* hcan,uint16_t ID, float _pos, float _vel,float _KP, float _KD, float _torq);
extern void CAN_CmdGimbal1(int16_t motor1, int16_t motor2);
extern void CAN_SendPowerData(float chassis_power, uint16_t buffer_energy, uint16_t chassis_power_limit);
extern void CAN_cmd_gimbal_2(int16_t yaw);
extern void CAN_CmdBoard4(uint8_t Vision_ID , uint16_t shooter_17mm_barrel_heat , uint8_t gimbal_state , uint16_t shooter_barrel_heat_limit);
extern void CAN_CmdBoard5( uint8_t game_progress);
extern void CAN_CmdBoard6(float launching_frequency);
extern void CAN_CmdBoard7(fp32 data);
extern void CAN_CmdBoard8(uint16_t current_HP,uint8_t game_progress,uint16_t shooter_barrel_cooling_value,uint8_t custom_flag);
extern void CAN_CmdBoard9(uint16_t stage_remain_time);



#endif
