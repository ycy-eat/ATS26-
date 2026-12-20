#include "CAN_receive.h"
#include "cmsis_os.h"
#include "main.h"
#include "bsp_rng.h"
#include "detect_task.h"
#include "usb_task.h"
extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;
refree1_ins_t yaw_acc;
#define get_motor_measure(ptr, data)                                 \
  {                                                                  \
    (ptr)->last_ecd = (ptr)->ecd;                                    \
    (ptr)->ecd = (uint16_t)((data)[0] << 8 | (data)[1]);             \
    (ptr)->speed_rpm = (uint16_t)((data)[2] << 8 | (data)[3]);       \
    (ptr)->given_current = (uint16_t)((data)[4] << 8 | (data)[5]);   \
    (ptr)->temperate = (data)[6];                                    \
    if ((ptr)->ecd - (ptr)->last_ecd > 4096)                         \
      (ptr)->round_cnt--;                                            \
    else if ((ptr)->ecd - (ptr)->last_ecd < -4096)                   \
      (ptr)->round_cnt++;                                            \
    (ptr)->total_angle = ((ptr)->round_cnt + 1) * 8192 + (ptr)->ecd; \
  }

//#define get_referee_data(ptr, data)                        \
//  {                                                        \
//    (ptr)->Vision_ID = (uint8_t)((data)[0]); \
//    (ptr)->shooter_17mm_1_barrel_heat = (uint16_t)((data)[1] << 8 | (data)[2]);                     \
//		 (ptr)->gimbal_state = (uint8_t)((data)[3]);              \
//    (ptr)->shooter_barrel_heat_limit = (uint16_t)((data)[4] << 8 | (data)[5]);                     \
//  }
#define get_referee_data(ptr, data)                        \
  {                                                        \
    (ptr)->Vision_ID = (uint8_t)((data)[0]); \
    (ptr)->shooter_17mm_barrel_heat = (uint16_t)((data)[1] << 8 | (data)[2]);                     \
	(ptr)->gimbal_state = (uint8_t)((data)[3]);              \
    (ptr)->shooter_barrel_heat_limit = (uint16_t)((data)[4] << 8 | (data)[5]);                     \
  }
  
  
	#define get_referee1_data(ptr, data)                        \
  {                                                        \
				memcpy(&(ptr)->launching_frequency,data,4);	                     \
  }
	#define get_referee2_data(ptr, data)                        \
  {                                                        \
				memcpy(&(ptr)->groy,data,4);	                     \
  }	  
	#define get_progress_data(ptr, data)                        \
  {                                                        \
				(ptr)->current_Hp = (uint16_t)((data)[0]<<8|(data)[1]);\
				(ptr)->game_progress = (uint8_t)((data)[2]);\
				(ptr)->shooter_barrel_cooling_value=(uint16_t)((data)[3]<<8|(data)[4]);\
  }	  
  #define get_time_data(ptr,data)							\
  {															\
	  (ptr)->stage_remain_time=(uint16_t)((data)[0]<<8|(data)[1]);	\
  }
  
  
  
/**
 * @brief  uint转float
 * @param  x_int   最大�?
 * @param  x_min   最小�?
 * @param  bits    位数
 */
float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
  float span = x_max - x_min;
  float offset = x_min;
  return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}
int16_t float_to_int16(float a, float a_max, float a_min, int16_t b_max, int16_t b_min) 
{ 
int16_t b = (a - a_min) / (a_max - a_min) * (float)(b_max - b_min) + 
(float)b_min + 0.5f; 
//加 0.5 使向下取整变成四舍五入 
 return b; 
} 

/**
 * @brief  float转uint
 * @param  x_int   最大�?
 * @param  x_min   最小�?
 * @param  bits    位数
 */
int float_to_uint(float x, float x_min, float x_max, int bits)
{
  float span = x_max - x_min;
  float offset = x_min;
  return (int)((x - offset) * ((float)((1 << bits) - 1)) / span);
}
motor_measure_t MOTOR_YAW2;
motor_measure_t ShootMotor[3];
motor_measure_t GimbalMotor[3];

static uint8_t gimbal_can_send_data[8];
refree_data_t Refree_data;
refree1_data_t Refree1_data;//弹速
game_state_t game_statee;//比赛状态进程
stage_remain_time_t stage_remain_time;

static CAN_TxHeaderTypeDef gimbal_tx_message;
static CAN_TxHeaderTypeDef shoot_tx_message;
static CAN_TxHeaderTypeDef board_tx_message;

static uint8_t shoot_can_send_data[8];
static uint8_t gimbal_GM6020_send_data[8];

static uint8_t board_send_data[8];
int16_t nav_data[3];
uint8_t nav_send_data[8];
Motor_t MOTOR1_t, MOTOR2_t, MOTOR3_t;
aaaz_t aazz;
int i = 0;

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{

  CAN_RxHeaderTypeDef rx_header;
	static CAN_RxPacketTypeDef packet;

  uint8_t rx_data[8];

  HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data);
  if (hcan->Instance == CAN2)
  {
    switch (rx_header.StdId)
    {
			case CAN_GM6020_YAW_ID:
      get_motor_measure(&GimbalMotor[1], rx_data);
      break;
			case CAN_Board4_ID:
      get_referee_data(&Refree_data, rx_data);
      break;
			case CAN_Board6_ID:
      get_referee1_data(&Refree1_data, rx_data);
      break;
			case CAN_Board8_ID:
	  get_progress_data(&game_statee,rx_data);
	  break;			
					case CAN_INS_ID:
		      get_referee2_data(&yaw_acc, rx_data);
      break;
			case CAN_Board9_ID:
	  get_time_data(&stage_remain_time,rx_data);
				
					
    }
		
  }
  else
  {
    switch (rx_header.StdId)
    {		
	
    case CAN_GM6020_PITCH_ID:
      get_motor_measure(&GimbalMotor[0], rx_data);
      break;
	case CAN_GM6020_YAW2_ID:
      get_motor_measure(&GimbalMotor[2], rx_data);
      break;
      case CAN_GM3508_RIGHT_FIRE_ID:
      get_motor_measure(&ShootMotor[2], rx_data);
      break;
    case CAN_GM3508_LEFT_FIRE_ID:
      get_motor_measure(&ShootMotor[1], rx_data);
      break;
    case CAN_GM2006_AMMUNITION_BOOSTER_ID:
      get_motor_measure(&ShootMotor[0], rx_data);
      break;  
  }
  }
}

void CAN_cmd_gimbal( int16_t pitch)
{
  uint32_t send_mail_box;
  gimbal_tx_message.StdId = 0x1FF;
  gimbal_tx_message.IDE = CAN_ID_STD;
  gimbal_tx_message.RTR = CAN_RTR_DATA;
  gimbal_tx_message.DLC = 0x08;
  gimbal_can_send_data[2] = (pitch >> 8);
  gimbal_can_send_data[3] = pitch;
  HAL_CAN_AddTxMessage(&hcan1, &gimbal_tx_message, gimbal_can_send_data, &send_mail_box);
}

void CAN_cmd_gimbal_2(int16_t yaw)
{
  uint32_t send_mail_box;
  gimbal_tx_message.StdId = 0x1FF;
  gimbal_tx_message.IDE = CAN_ID_STD;
  gimbal_tx_message.RTR = CAN_RTR_DATA;
  gimbal_tx_message.DLC = 0x08;
  gimbal_can_send_data[0] = (yaw >> 8);
  gimbal_can_send_data[1] = yaw;
  HAL_CAN_AddTxMessage(&hcan2, &gimbal_tx_message, gimbal_can_send_data, &send_mail_box);
}

void CAN_cmd_gimbal_3(int16_t yaw2)
{
  uint32_t send_mail_box;
  gimbal_tx_message.StdId = 0x2FF;
  gimbal_tx_message.IDE = CAN_ID_STD;
  gimbal_tx_message.RTR = CAN_RTR_DATA;
  gimbal_tx_message.DLC = 0x08;
  gimbal_can_send_data[4] = (yaw2 >> 8);
  gimbal_can_send_data[5] = yaw2;
  HAL_CAN_AddTxMessage(&hcan1, &gimbal_tx_message, gimbal_can_send_data, &send_mail_box);
}

void CAN_CmdShoot(int16_t right, int16_t left, int16_t Trigger,int16_t A)
{
  uint32_t send_mail_box;
  shoot_tx_message.StdId = CAN_SHOOT_ALL_ID;
  shoot_tx_message.IDE = CAN_ID_STD;
  shoot_tx_message.RTR = CAN_RTR_DATA;
  shoot_tx_message.DLC = 0x08;
  shoot_can_send_data[0] = right >> 8;
  shoot_can_send_data[1] = right;
  shoot_can_send_data[2] = left >> 8;
  shoot_can_send_data[3] = left;
  shoot_can_send_data[4] = Trigger >> 8;
  shoot_can_send_data[5] = Trigger;
	shoot_can_send_data[6] = A >> 8;
  shoot_can_send_data[7] = A;

  HAL_CAN_AddTxMessage(&hcan1, &shoot_tx_message, shoot_can_send_data, &send_mail_box);
}

void CAN_CmdBoard(int16_t RC_CH1, int16_t RC_CH2, int16_t RC_CH3, uint8_t S_Left, uint8_t S_Right)
{
  uint32_t send_mail_box;
  board_tx_message.StdId = CAN_Board_ID;
  board_tx_message.IDE = CAN_ID_STD;
  board_tx_message.RTR = CAN_RTR_DATA;
  board_tx_message.DLC = 0x08;
  board_send_data[0] = RC_CH1 >> 8;
  board_send_data[1] = RC_CH1;
  board_send_data[2] = RC_CH2 >> 8;
  board_send_data[3] = RC_CH2;
  board_send_data[4] = RC_CH3 >> 8;
  board_send_data[5] = RC_CH3;
  board_send_data[6] = S_Left;
  board_send_data[7] = S_Right;
  HAL_CAN_AddTxMessage(&hcan2, &board_tx_message, board_send_data, &send_mail_box);
}

void CAN_CmdBoard2(int16_t RC_CH5, int16_t key, uint16_t gimbal_angle, uint16_t yaw_ecd)
{
  uint32_t send_mail_box;
  board_tx_message.StdId = CAN_Board2_ID;
  board_tx_message.IDE = CAN_ID_STD;
  board_tx_message.RTR = CAN_RTR_DATA;
  board_tx_message.DLC = 0x08;
  board_send_data[0] = RC_CH5 >> 8;
  board_send_data[1] = RC_CH5;
  board_send_data[2] = key >> 8;
  board_send_data[3] = key;
  board_send_data[4] = gimbal_angle >> 8;
  board_send_data[5] = gimbal_angle;
  board_send_data[6] = yaw_ecd >> 8;
  board_send_data[7] = yaw_ecd;
	
  HAL_CAN_AddTxMessage(&hcan2, &board_tx_message, board_send_data, &send_mail_box);
}
void CAN_CmdBoard5(uint8_t vision_state)
{
  uint32_t send_mail_box;
  board_tx_message.StdId = CAN_Board5_ID;
  board_tx_message.IDE = CAN_ID_STD;
  board_tx_message.RTR = CAN_RTR_DATA;
  board_tx_message.DLC = 0x08;
  board_send_data[0] = vision_state;

	
  HAL_CAN_AddTxMessage(&hcan2, &board_tx_message, board_send_data, &send_mail_box);
}
void CAN_CmdBoard3(ReceivedPacketTwist_s *Navigation_speed_set)
{
  uint32_t send_mail_box;

  board_tx_message.StdId = CAN_Board3_ID;
  board_tx_message.IDE = CAN_ID_STD;
  board_tx_message.RTR = CAN_RTR_DATA;
  board_tx_message.DLC = 0x08;
	nav_data[0]=float_to_int16(Navigation_speed_set->vx, 2, -2, 32000, -32000);
	nav_data[1]=float_to_int16(Navigation_speed_set->vy,2, -2, 32000, -32000);
	nav_data[2]=float_to_int16(Navigation_speed_set->wz, 6, -6, 32000, -32000);

  nav_send_data[0] = nav_data[0]>> 8;
  nav_send_data[1] = nav_data[0];
  nav_send_data[2] = nav_data[1]>> 8;
	nav_send_data[3] = nav_data[1];
  nav_send_data[4] = nav_data[2]>> 8;
  nav_send_data[5] = nav_data[2];
  HAL_CAN_AddTxMessage(&hcan2, &board_tx_message, nav_send_data, &send_mail_box);
}


/*DM Motor*/

/**
 * @brief  电机命令
 * @param  hcan   CAN的句�?
 * @param  ID     数据帧的ID
 * @param  data   命令�?
 */

/**
 * @brief  MIT模式控下控制�?
 * @param  hcan   CAN的句�?
 * @param  ID     数据帧的ID
 * @param  _pos   位置给定
 * @param  _vel   速度给定
 * @param  _KP    位置比例系数
 * @param  _KD    位置�?分系�?
 * @param  _torq  �?矩给定�?
 */
void MIT_CtrlMotor(CAN_HandleTypeDef *hcan, uint16_t ID, float _pos, float _vel, float _KP, float _KD, float _torq)
{
  static CAN_TxPacketTypeDef packet;
  uint16_t pos_tmp, vel_tmp, kp_tmp, kd_tmp, tor_tmp;

  packet.hdr.StdId = ID;
  packet.hdr.IDE = CAN_ID_STD;
  packet.hdr.RTR = CAN_RTR_DATA;
  packet.hdr.DLC = 0x08;

  pos_tmp = float_to_uint(_pos, P_MIN, P_MAX, 16);
  vel_tmp = float_to_uint(_vel, V_MIN, V_MAX, 12);
  kp_tmp = float_to_uint(_KP, KP_MIN, KP_MAX, 12);
  kd_tmp = float_to_uint(_KD, KD_MIN, KD_MAX, 12);
  tor_tmp = float_to_uint(_torq, T_MIN, T_MAX, 12);

  packet.payload[0] = (pos_tmp >> 8);
  packet.payload[1] = pos_tmp;
  packet.payload[2] = (vel_tmp >> 4);
  packet.payload[3] = ((vel_tmp & 0xF) << 4) | (kp_tmp >> 8);
  packet.payload[4] = kp_tmp;
  packet.payload[5] = (kd_tmp >> 4);
  packet.payload[6] = ((kd_tmp & 0xF) << 4) | (tor_tmp >> 8);
  packet.payload[7] = tor_tmp;

  // 找到空的发送邮箱，把数�?发送出�?
  if (HAL_CAN_AddTxMessage(hcan, &packet.hdr, packet.payload, (uint32_t *)CAN_TX_MAILBOX0) != HAL_OK) //
  {
    if (HAL_CAN_AddTxMessage(hcan, &packet.hdr, packet.payload, (uint32_t *)CAN_TX_MAILBOX1) != HAL_OK)
    {
      HAL_CAN_AddTxMessage(hcan, &packet.hdr, packet.payload, (uint32_t *)CAN_TX_MAILBOX2);
    }
  }
}

/**
 * @brief  位置速度模式控下控制�?
 * @param  hcan   CAN的句�?
 * @param  ID     数据帧的ID
 * @param  _pos   位置给定
 * @param  _vel   速度给定
 */
void PosSpeed_CtrlMotor(CAN_HandleTypeDef *hcan, uint16_t ID, float _pos, float _vel)
{
  static CAN_TxPacketTypeDef packet;
  uint8_t *pbuf, *vbuf;
  pbuf = (uint8_t *)&_pos;
  vbuf = (uint8_t *)&_vel;

  packet.hdr.StdId = ID;
  packet.hdr.IDE = CAN_ID_STD;
  packet.hdr.RTR = CAN_RTR_DATA;
  packet.hdr.DLC = 0x08;

  packet.payload[0] = *pbuf;
  ;
  packet.payload[1] = *(pbuf + 1);
  packet.payload[2] = *(pbuf + 2);
  packet.payload[3] = *(pbuf + 3);
  packet.payload[4] = *vbuf;
  packet.payload[5] = *(vbuf + 1);
  packet.payload[6] = *(vbuf + 2);
  packet.payload[7] = *(vbuf + 3);

  // 找到空的发送邮箱，把数�?发送出�?
  if (HAL_CAN_AddTxMessage(hcan, &packet.hdr, packet.payload, (uint32_t *)CAN_TX_MAILBOX0) != HAL_OK) //
  {
    if (HAL_CAN_AddTxMessage(hcan, &packet.hdr, packet.payload, (uint32_t *)CAN_TX_MAILBOX1) != HAL_OK)
    {
      HAL_CAN_AddTxMessage(hcan, &packet.hdr, packet.payload, (uint32_t *)CAN_TX_MAILBOX2);
    }
  }
}

/**
 * @brief  速度模式控下控制�?
 * @param  hcan   CAN的句�?
 * @param  ID     数据帧的ID
 * @param  _vel   速度给定
 */
void Speed_CtrlMotor(CAN_HandleTypeDef *hcan, uint16_t ID, float _vel)
{
  static CAN_TxPacketTypeDef packet;
  uint8_t *vbuf;
  vbuf = (uint8_t *)&_vel;

  packet.hdr.StdId = ID;
  packet.hdr.IDE = CAN_ID_STD;
  packet.hdr.RTR = CAN_RTR_DATA;
  packet.hdr.DLC = 0x04;

  packet.payload[0] = *vbuf;
  packet.payload[1] = *(vbuf + 1);
  packet.payload[2] = *(vbuf + 2);
  packet.payload[3] = *(vbuf + 3);

  // 找到空的发送邮箱，把数�?发送出�?
  if (HAL_CAN_AddTxMessage(hcan, &packet.hdr, packet.payload, (uint32_t *)CAN_TX_MAILBOX0) != HAL_OK) //
  {
    if (HAL_CAN_AddTxMessage(hcan, &packet.hdr, packet.payload, (uint32_t *)CAN_TX_MAILBOX1) != HAL_OK)
    {
      HAL_CAN_AddTxMessage(hcan, &packet.hdr, packet.payload, (uint32_t *)CAN_TX_MAILBOX2);
    }
  }
}

/**
 * @brief  电机命令
 * @param  hcan   CAN的句�?
 * @param  ID     数据帧的ID
 * @param  data   命令�?
 */
void Enable_CtrlMotor(CAN_HandleTypeDef *hcan, uint8_t ID, uint8_t data0, uint8_t data1, uint8_t data2, uint8_t data3, uint8_t data4, uint8_t data5, uint8_t data6, uint8_t data7)
{
  static CAN_TxPacketTypeDef packet;

  packet.hdr.StdId = ID;
  packet.hdr.IDE = CAN_ID_STD;
  packet.hdr.RTR = CAN_RTR_DATA;
  packet.hdr.DLC = 0x08;
  packet.payload[0] = (uint8_t)data0;
  packet.payload[1] = (uint8_t)data1;
  packet.payload[2] = (uint8_t)data2;
  packet.payload[3] = (uint8_t)data3;
  packet.payload[4] = (uint8_t)data4;
  packet.payload[5] = (uint8_t)data5;
  packet.payload[6] = (uint8_t)data6;
  packet.payload[7] = (uint8_t)data7;

  /*找到空的发送邮箱，把数�?发送出�?*/
  if (HAL_CAN_AddTxMessage(hcan, &packet.hdr, packet.payload, (uint32_t *)CAN_TX_MAILBOX0) != HAL_OK) //
  {
    if (HAL_CAN_AddTxMessage(hcan, &packet.hdr, packet.payload, (uint32_t *)CAN_TX_MAILBOX1) != HAL_OK)
    {
      HAL_CAN_AddTxMessage(hcan, &packet.hdr, packet.payload, (uint32_t *)CAN_TX_MAILBOX2);
    }
  }
}

const motor_measure_t *get_yaw2_gimbal_motor_measure_point(void)
{
  return &GimbalMotor[2];
}
const motor_measure_t *get_yaw_gimbal_motor_measure_point(void)
{
  return &GimbalMotor[1];
}

const motor_measure_t *get_pitch_gimbal_motor_measure_point(void)
{
  return &GimbalMotor[0];
}

const motor_measure_t *get_shoot_trigger_measure_point(void)
{
  return &ShootMotor[0];
}

const motor_measure_t *get_shoot_fire_left_point(void)
{
  return &ShootMotor[1];
}

const motor_measure_t *get_shoot_fire_right_point(void)
{
  return &ShootMotor[2];
}
//const motor_measure_t *get_yaw2_gimbal_motor_measure_point(void)
//{
//		return &MOTOR_YAW2;
//}

