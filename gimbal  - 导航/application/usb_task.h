#ifndef USB_TYPEDEF_H
#define USB_TYPEDEF_H

//#include "attribute_typedef.h"
#include "struct_typedef.h"
#include <stdint.h>
#include <stdbool.h>
#define DEBUG_PACKAGE_NUM 10

#define DATA_DOMAIN_OFFSET 0x08
#define FIXED_ROTATION_SPEED  20.0f   // 单位 rad/s，可根据需要修改

// clang-format off
#define SEND_SOF    ((uint8_t)0x5A)
#define RECEIVE_SOF ((uint8_t)0x5A)

#define AutoAim_SOF ((uint8_t)0x5A)
#define AutoAim_SOF_r ((uint8_t)0xA5)

#define DEBUG_DATA_SEND_ID        ((uint8_t)0x01)
#define IMU_DATA_SEND_ID          ((uint8_t)0x02)
#define GAME_STATE_SEND_ID   (		(uint8_t)0x03)
#define ROBOT_STATE_SEND_ID       ((uint8_t)0x04)
#define RFID_SEND_ID    					((uint8_t)0x05)
#define ALL_ROBOT_HP_SEND_ID      ((uint8_t)0x06)
#define GAME_STATUS_SEND_ID       ((uint8_t)0x07) 
#define ROBOT_MOTION_DATA_SEND_ID ((uint8_t)0x08)
#define GROUND_ROBOT_POSITION_SEND_ID ((uint8_t)0x09)
#define RFID_STATUS_SEND_ID       ((uint8_t)0x0A)
#define ROBOT_STATUS_SEND_ID      ((uint8_t)0x0B)
#define JOINT_STATE_SEND_ID       ((uint8_t)0x0C)
#define BUFF_SEND_ID              ((uint8_t)0x0D)
//姿态转换
#define MODE_DATA_SEND_ID         ((uint8_t)0x0E)
//新增云台状态
//#define JOINT_STATE3_SEND_ID	   ((uint8_t)0x0F)
#define ROBOT_CMD_DATA_RECEIVE_ID  ((uint8_t)0x01)
#define PID_DEBUG_DATA_RECEIVE_ID  ((uint8_t)0x02)
#define VIRTUAL_RC_DATA_RECEIVE_ID ((uint8_t)0x03)
// clang-format on

typedef __packed struct
{
    uint8_t sof;  // 数据帧起始字节，固定值为 0x5A
    uint8_t len;  // 数据段长度
    uint8_t id;   // 数据段id
    uint8_t crc;  // 数据帧头的 CRC8 校验
}  FrameHeader_t;
/*-------------------- Send --------------------*/

// 串口调试数据包
typedef __packed struct
{
    FrameHeader_t frame_header;  // 数据段id = 0x01
    uint32_t time_stamp;
    __packed struct 
    {
        uint8_t name[10];
        uint8_t type;
        float data;
    }  packages[DEBUG_PACKAGE_NUM];
    uint16_t checksum;
}  SendDataDebug_s;

// IMU 数据包
typedef __packed struct
{
    FrameHeader_t frame_header;  // 数据段id = 0x02
    uint32_t time_stamp;
   __packed  struct
    {
        float yaw;    // rad
        float pitch;  // rad
        float roll;   // rad

        float yaw_vel;    // rad/s
        float pitch_vel;  // rad/s
        float roll_vel;   // rad/s

        // float x_accel;  // m/s^2
        // float y_accel;  // m/s^2
        // float z_accel;  // m/s^2
    } data;
    uint16_t crc;
}  SendDataImu_s;

// 机器人信息数据包
typedef __packed struct
{
    FrameHeader_t frame_header;  // 数据段id = 0x03
    uint32_t time_stamp;
    __packed  struct
    {
        /// @brief 机器人部位类型 2 bytes
         __packed struct
        {
            uint16_t chassis : 3;
            uint16_t gimbal : 3;
            uint16_t shoot : 3;
            uint16_t arm : 3;
            uint16_t custom_controller : 3;
            uint16_t reserve : 1;
        } type;
        /// @brief 机器人部位状态 1 byte
        /// @note 0: 正常，1: 错误
       __packed struct
        {
            uint8_t chassis : 1;
            uint8_t gimbal : 1;
            uint8_t shoot : 1;
            uint8_t arm : 1;
            uint8_t custom_controller : 1;
            uint8_t reserve : 3;
        }  state;
        // /// @brief 机器人裁判系统信息 7 bytes
        // struct
        // {
        //     uint8_t id;
        //     uint8_t color;  // 0-red 1-blue 2-unknown
        //     bool attacked;
        //     uint16_t hp;
        //     uint16_t heat;
        // } __packed__ referee;
    } data;
    uint16_t crc;
} SendDataRobotStateInfo_s;



//比赛状态数据包
typedef __packed struct
{
	  FrameHeader_t frame_header;  
    uint32_t time_stamp;
	
    uint8_t Game_type : 4;
    uint8_t Game_progress : 4;
    uint16_t Stage_remain_time;
    uint64_t syncTimeStamp;
} Game_Status_t;



//机器人状态数据包
typedef __packed struct 
{  
		FrameHeader_t frame_header;  
    uint32_t time_stamp;
	
		uint8_t Robot_id; 
		uint8_t Robot_level; 
		uint16_t Current_HP; 
		uint16_t Maximum_HP; 
		uint16_t Shooter_barrel_cooling_value; 
		uint16_t Shooter_barrel_heat_limit; 
		uint16_t Chassis_power_limit; 
		uint8_t Power_management_gimbal_output : 1; 
		uint8_t Power_management_chassis_output : 1; 
 uint8_t Power_management_shooter_output : 1; 
}Robot_status_t; 


// RFID数据包
typedef __packed struct /*0X0209*/
{ 
    FrameHeader_t frame_header;  // 数据段id = 0x04
    uint32_t time_stamp;
 uint32_t Rfid_status; 
}Rfid_status_t;

// 事件数据包

typedef __packed struct
{
    FrameHeader_t frame_header;  // 数据段id = 0x04
    uint32_t time_stamp;

      __packed struct
    {
        uint8_t non_overlapping_supply_zone : 1;
        uint8_t overlapping_supply_zone : 1;
        uint8_t supply_zone : 1;

        uint8_t small_energy : 1;
        uint8_t big_energy : 1;

        uint8_t central_highland : 2;
        uint8_t reserved1 : 1;
        uint8_t trapezoidal_highland : 2;

        uint8_t center_gain_zone : 2;
        uint8_t reserved2 : 4;
    }  data;
    uint16_t crc;
}  SendDataEvent_s;

// PID调参数据包
typedef __packed struct
{
    FrameHeader_t frame_header;  // 数据段id = 0x05
    uint32_t time_stamp;
   __packed   struct
    {
        float fdb;
        float ref;
        float pid_out;
    }  data;
    uint16_t crc;
}  SendDataPidDebug_s;

// 全场机器人hp信息数据包
typedef __packed struct
{
    FrameHeader_t frame_header;  // 数据段id = 0x06
    uint32_t time_stamp;
     __packed struct
    {
        uint16_t red_1_robot_hp;
        uint16_t red_2_robot_hp;
        uint16_t red_3_robot_hp;
        uint16_t red_4_robot_hp;
        uint16_t red_7_robot_hp;
        uint16_t red_outpost_hp;
        uint16_t red_base_hp;
        uint16_t blue_1_robot_hp;
        uint16_t blue_2_robot_hp;
        uint16_t blue_3_robot_hp;
        uint16_t blue_4_robot_hp;
        uint16_t blue_7_robot_hp;
        uint16_t blue_outpost_hp;
        uint16_t blue_base_hp;
    }  data;
    uint16_t crc;
}  SendDataAllRobotHp_s;

// 比赛信息数据包
typedef __packed struct
{
    FrameHeader_t frame_header;  // 数据段id = 0x07
    uint32_t time_stamp;
     __packed struct
    {
        uint8_t game_progress;
        uint16_t stage_remain_time;
    }  data;
    uint16_t crc;
}  SendDataGameStatus_s;

// 地面机器人位置数据包
typedef __packed struct
{
    FrameHeader_t frame_header;  // 数据段id = 0x08
    uint32_t time_stamp;
    
     __packed struct
    {
        float hero_x;
        float hero_y;

        float engineer_x;
        float engineer_y;

        float standard_3_x;
        float standard_3_y;

        float standard_4_x;
        float standard_4_y;

        float standard_5_x;
        float standard_5_y;
    }  data;
    uint16_t crc;
}  SendDataGroundRobotPosition_s;

// 机器人运动数据包
typedef __packed struct
{
    FrameHeader_t frame_header;  // 数据段id = 0x09
    uint32_t time_stamp;
     __packed struct
    {
       __packed struct
        {
            float vx;
            float vy;
            float wz;
        }  speed_vector;
    }  data;
    uint16_t crc;
}  SendDataRobotMotion_s;

// RFID状态数据包
typedef __packed struct
{
    FrameHeader_t frame_header;  // 数据段id = 0x0A
    uint32_t time_stamp;

     __packed struct
    {
        uint32_t base_gain_point : 1;
        uint32_t central_highland_gain_point : 1;
        uint32_t enemy_central_highland_gain_point : 1;
        uint32_t friendly_trapezoidal_highland_gain_point : 1;
        uint32_t enemy_trapezoidal_highland_gain_point : 1;
        uint32_t friendly_fly_ramp_front_gain_point : 1;
        uint32_t friendly_fly_ramp_back_gain_point : 1;
        uint32_t enemy_fly_ramp_front_gain_point : 1;
        uint32_t enemy_fly_ramp_back_gain_point : 1;
        uint32_t friendly_central_highland_lower_gain_point : 1;
        uint32_t friendly_central_highland_upper_gain_point : 1;
        uint32_t enemy_central_highland_lower_gain_point : 1;
        uint32_t enemy_central_highland_upper_gain_point : 1;
        uint32_t friendly_highway_lower_gain_point : 1;
        uint32_t friendly_highway_upper_gain_point : 1;
        uint32_t enemy_highway_lower_gain_point : 1;
        uint32_t enemy_highway_upper_gain_point : 1;
        uint32_t friendly_fortress_gain_point : 1;
        uint32_t friendly_outpost_gain_point : 1;
        uint32_t friendly_supply_zone_non_exchange : 1;
        uint32_t friendly_supply_zone_exchange : 1;
        uint32_t friendly_big_resource_island : 1;
        uint32_t enemy_big_resource_island : 1;
        uint32_t center_gain_point : 1;  
        uint32_t reserved : 8;    
    }  data;
    uint16_t crc;            
}  SendDataRfidStatus_s;

// 机器人状态数据包
typedef __packed struct
{
    FrameHeader_t frame_header;  // 数据段id = 0x0B
    uint32_t time_stamp;

      __packed struct
    {
        uint8_t robot_id;
        uint8_t robot_level;
        uint16_t current_up;
        uint16_t maximum_hp;
		uint8_t robot_mode;
        uint16_t shooter_barrel_cooling_value;
        uint16_t shooter_barrel_heat_limit;

        uint16_t shooter_17mm_1_barrel_heat;

        float robot_pos_x;
        float robot_pos_y;
        float robot_pos_angle;

        uint8_t armor_id : 4;
        uint8_t hp_deduction_reason : 4;

        uint16_t projectile_allowance_17mm;
        uint16_t remaining_gold_coin;     

		
    }  data;
    uint16_t crc;
}  SendDataRobotStatus_s;

typedef __packed struct
{
	uint8_t header;
  uint8_t detect_color :1;
  uint8_t task_mode :2; 
  bool reset_tracker :1;
  uint8_t is_play :1;
  bool change_target :1;
	uint8_t reserved :2;
  float roll;
  float pitch;
  float yaw;
  float aim_x;
  float aim_y;
  float aim_z;
  uint16_t game_time;  // (s) game time [0, 450]
  uint32_t timestamp;  // (ms) board time
  uint16_t checksum;
} Vision_send_t;

 //云台状态数据包
typedef __packed struct
{
    FrameHeader_t frame_header;  // 数据段id = 0x0C
    uint32_t time_stamp;
     __packed struct
    {
        float big_yaw;
        float small_yaw;
		float pitch;

    }  data;
    uint16_t crc;
}  SendDataJointState_s;

////新增云台状态数据包
//typedef __packed struct
//{
//	FrameHeader_t frame_header;//数据段id=0x0F
//	uint32_t time_stamp;
//	__packed struct
//    {
//        float big_yaw;
//        float small_yaw;
//		float pitch;
//    }  data;
//    uint16_t crc;

//} SendJointState3Data_s;

// 机器人增益和底盘能量数据包
typedef __packed struct
{
    FrameHeader_t frame_header;
    uint32_t time_stamp;

     __packed struct
    {
        uint8_t recovery_buff;
        uint8_t cooling_buff;
        uint8_t defence_buff;
        uint8_t vulnerability_buff;
        uint16_t attack_buff;
        uint8_t remaining_energy;
    }  data;

    uint16_t crc;
}  SendDataBuff_s;

////机器人姿态转换数据包
//typedef __packed struct
//{
//    FrameHeader_t frame_header;  // 数据段id = 0x0C
//    uint32_t time_stamp;
//     __packed struct
//    {
//        uint8_t mode1;
//        uint8_t mode2;
//		uint8_t mode3;

//    }  data;
//	
//    uint16_t crc;
//}  SendDataMode_s;







/*-------------------- Receive --------------------*/
typedef __packed struct RobotCmdData
{
    FrameHeader_t frame_header;  // 数据段id = 0x01
    uint32_t time_stamp;
     __packed struct
    {
         __packed struct
        {
            float vx;
            float vy;
            float wz;
			bool stop;
			enum mode
			{
				Move=0,//移动
				Attack=1,//进攻
				Defend=2,//防御
			}mode;
        }  speed_vector;
         __packed struct
        {
            float roll;
            float pitch;
            float yaw;
            float leg_lenth;
        }  chassis;
         __packed struct
        {
            float pitch;
            float yaw;
        }  gimbal;
         __packed struct
        {
            uint8_t fire;
            uint8_t fric_on;
        }  shoot;
		__packed struct
        {
            bool tracking;
        }  tracking;
		__packed struct
        {
            uint8_t custom_flag;
        }  custom_flag;
    }  data;
    uint16_t checksum;		
 }  ReceiveDataRobotCmd_s;

// PID调参数据包
typedef __packed struct
{
    FrameHeader_t frame_header;  // 数据段id = 0x02
    uint32_t time_stamp;
     __packed struct
    {
        float kp;
        float ki;
        float kd;
        float max_out;
        float max_iout;
    }  data;
    uint16_t crc;
}  ReceiveDataPidDebug_s;

// 虚拟遥控器数据包
typedef __packed struct
{
    FrameHeader_t frame_header;  // 数据段id = 0x03
    uint32_t time_stamp;
    uint16_t crc;
}  ReceiveDataVirtualRc_s;


/*******NEW*******/




/*******OLD*******/
typedef  __packed struct
{
  uint8_t header;
	uint8_t state : 2;
	uint8_t id : 3;
	uint8_t armors_num : 2;
  float x;
  float y;
  float z;
  float yaw;
  float vx;
  float vy;
  float vz;
  float v_yaw;
  float r1;
  float r2;
  float dz;
	//float armor_area;
	uint32_t cap_timestamp;
	uint16_t t_offset;
  uint16_t checksum;
}VisionRecvData_t;

typedef struct
{
  float pitch;
  float yaw;
} __attribute__((packed)) SendNavigation_t;
	
typedef struct
{
  float vx;
  float vy;
  float wz;
} __attribute__((packed)) ReceivedPacketTwist_s;

typedef struct
{
  uint8_t header;
  uint16_t red_1_robot_hp;
  uint16_t red_2_robot_hp;
  uint16_t red_3_robot_hp;
  uint16_t red_4_robot_hp;
  uint16_t red_5_robot_hp;
  uint16_t red_7_robot_hp;
  uint16_t red_outpost_hp;
  uint16_t red_base_hp;
  uint16_t blue_1_robot_hp;
  uint16_t blue_2_robot_hp;
  uint16_t blue_3_robot_hp;
  uint16_t blue_4_robot_hp;
  uint16_t blue_5_robot_hp;
  uint16_t blue_7_robot_hp;
  uint16_t blue_outpost_hp;
  uint16_t blue_base_hp;
  uint16_t checksum;
} __attribute__((packed)) SendPacketAllRobotHP_s;

typedef struct
{
  uint8_t header;
  uint8_t game_progress;
  uint16_t stage_remain_time;
  uint16_t checksum;
} __attribute__((packed)) SendPacketGameStatus_s;

typedef struct
{
  uint8_t header;
  uint8_t robot_id;
  uint16_t current_hp;
  uint16_t shooter_heat;
  bool team_color; // 0-red 1-blue
  bool is_attacked;
  uint16_t checksum;
} __attribute__((packed)) SendPacketRobotStatus_s;

typedef struct
{
  uint8_t header;
  uint16_t ecd_set;
  uint16_t checksum;
} __attribute__((packed)) InputPCData_s;

typedef struct
{
  uint8_t header;
  uint16_t length;
  uint8_t name_1[10];
  uint8_t type_1;
  float data_1;
  uint8_t name_2[10];
  uint8_t type_2;
  float data_2;
  uint8_t name_3[10];
  uint8_t type_3;
  float data_3;
  uint8_t name_4[10];
  uint8_t type_4;
  float data_4;
  uint8_t name_5[10];
  uint8_t type_5;
  float data_5;
  uint8_t name_6[10];
  uint8_t type_6;
  float data_6;
  uint8_t name_7[10];
  uint8_t type_7;
  float data_7;
  uint8_t name_8[10];
  uint8_t type_8;
  float data_8;
  uint8_t name_9[10];
  uint8_t type_9;
  float data_9;
  uint8_t name_10[10];
  uint8_t type_10;
  float data_10;
  uint16_t checksum;
} __attribute__((packed)) OutputPCData_s;

extern void usb_task(void const *argument);
extern ReceivedPacketTwist_s Navigation_speed_set;
extern  VisionRecvData_t ReceivedPacketVision;
extern  Vision_send_t SendPacketVision;
extern ReceivedPacketTwist_s *get_navigation_data_point();
extern inline uint8_t GetUsbStatus(void);
extern inline float GetScCmdChassisSpeed(uint8_t axis);
extern inline float GetScCmdChassisVelocity(uint8_t axis);
extern inline float GetScCmdChassisAngle(uint8_t axis);
extern inline float GetScCmdChassisHeight(void);
extern inline float GetScCmdGimbalAngle(uint8_t axis);
extern inline bool GetScCmdFire(void);
extern inline bool GetScCmdFricOn(void);
extern inline float GetVirtualRcCh(uint8_t channel);
extern inline char GetVirtualRcSw(uint8_t channel);

void chassis_state(void);

//***********//

// 数据名称宏
#define IMU_NAME "imu_data"
#define CHASSIS_FDB_SPEED_NAME "chassis_fdb_speed"
#define ROBOT_CMD_DATA_NAME "ROBOT_CMD_DATA"
#define USB_OFFLINE_NAME "usb_offline"
#define VIRTUAL_RC_NAME "virtual_rc_ctrl"
#define CALI_BUZZER_STATE_NAME "CaliBuzzerState"

typedef enum
{
    CALI_BUZZER_OFF = 0,
    CALI_BUZZER_BEGIN,
    CALI_BUZZER_MIDDLE_TIME,
    CALI_BUZZER_GIMBAL,
    CALI_BUZZER_IMU,
    CALI_BUZZER_CHASSIS,
} CaliBuzzerState_e;

typedef struct __Imu
{
    float yaw, pitch, roll;              // rad
    float yaw_vel, pitch_vel, roll_vel;  // rad/s
    float x_accel, y_accel, z_accel;     // m/s^2
} Imu_t;

typedef struct  // 底盘速度向量结构体
{
    float vx;  // (m/s) x方向速度
    float vy;  // (m/s) y方向速度
    float wz;  // (rad/s) 旋转速度
} ChassisSpeedVector_t;

//typedef struct
//{
//    ChassisSpeedVector_t speed_vector;
//    struct
//    {
//        float roll;
//        float pitch;
//        float yaw;
//        float leg_length;
//    } chassis;
// 
//    struct
//    {
//        float pitch;
//        float yaw;
//    } gimbal;

//    struct
//    {
//        bool fire;
//        bool fric_on;
//    } shoot;
//	struct
//    {
//         bool tracking;
//    }  tracking;
//	struct
//     {
//         uint8_t custom_flag;
//     }  custom_flag;
//	
//} RobotCmdData_t;
typedef struct
{
    ChassisSpeedVector_t speed_vector;
    struct
    {
        float roll;
        float pitch;
        float yaw;
        float leg_length;
    } chassis;
 
    struct
    {
        float pitch;
        float yaw;
    } gimbal;

    struct
    {
        bool fire;
        bool fric_on;
    } shoot;
	struct
    {
         bool tracking;
    } tracking;
	uint8_t posture_mode;//姿态模式
	struct
     {
         uint8_t custom_flag;
     }  custom_flag;
	
} RobotCmdData_t;
//struct SendRobotCmdData
//{
//  HeaderFrame frame_header;

//  uint32_t time_stamp;

//  struct
//  {
//    struct
//    {
//      float vx;
//      float vy;
//      float wz;
//      bool stop;
//      // 上层行为树下发给下位机的姿态模式：
//      // 0=Move，1=Attack，2=Defend。
//      // 该字段由 standard_robot_pp_ros2 订阅 decision/robot_mode 后写入。
//      // 如果后续新增第四种姿态，这里的枚举、上层行为树和文档必须同步修改。
//      enum mode
//      {
//        Move = 0,
//        Attack = 1,
//        Defend = 2,
//      } mode;
//    } __attribute__((packed)) speed_vector;

//    struct
//    {
//      float roll;
//      float pitch;
//      float yaw;
//      float leg_lenth;
//    } __attribute__((packed)) chassis;

//    struct
//    {
//      float pitch;
//      float yaw;
//    } __attribute__((packed)) gimbal;

//    struct
//    {
//      uint8_t fire;
//      uint8_t fric_on;
//    } __attribute__((packed)) shoot;

//    struct
//    {
//      bool tracking;
//    } __attribute__((packed)) tracking;
//	
//  } __attribute__((packed)) data;

//  uint16_t checksum;
//} __attribute__((packed));
//***********//



#endif  // USB_TYPEDEF_H
