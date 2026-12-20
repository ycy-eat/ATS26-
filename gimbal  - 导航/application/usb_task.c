/**
  ****************************(C) COPYRIGHT 2024 Polarbear*************************
  * @file       usb_task.c/h
  * @brief      通过USB串口与上位机通信
  * @note
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Jun-24-2024     Penguin         1. done

  @verbatim
  =================================================================================

  =================================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2024 Polarbear*************************
*/

#include "usb_task.h"
#include "CAN_receive.h"
#include <stdbool.h>
#include <string.h>
#include "referee.h"
#include "CRC8_CRC16.h"
#include "cmsis_os.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include "usbd_conf.h"
#include "referee_usart_task.h"
#include "INS_task.h"

#if INCLUDE_uxTaskGetStackHighWaterMark
uint32_t usb_high_water;
#endif

#define USB_TASK_CONTROL_TIME 100  // ms

#define USB_OFFLINE_THRESHOLD 100  // ms
#define USB_CONNECT_CNT 10

// clang-format off
#define SEND_DURATION_RobotMotion 10  // ms
#define SEND_DURATION_Debug       5   // ms
#define SEND_DURATION_Imu         5   // ms
#define SEND_DURATION_GameStateInfo         5   // ms
#define SEND_DURATION_RobotState       5
#define SEND_DURATION_Rfid           5
//#define SEND_DURATION_RobotStateInfo   10  // ms
//#define SEND_DURATION_Event       10  // ms
//#define SEND_DURATION_Pid         10  // ms
//#define SEND_DURATION_AllRobotHp  10  // ms
#define SEND_DURATION_GameStatus  10  // ms
#define SEND_DURATION_Mode          10   // ms
//新增云台
//#define SEND_DURATION_JointState3    5     //ms
//#define SEND_DURATION_GroundRobotPosition   10// ms
//#define SEND_DURATION_RfidStatus   10// ms
//#define SEND_DURATION_RobotStatus  10// ms
#define SEND_DURATION_JointState   5// ms
//#define SEND_DURATION_Buff         10// ms

// clang-format on

#define USB_RX_DATA_SIZE 256  // byte
#define USB_RECEIVE_LEN 150   // byte
#define HEADER_SIZE 4         // byte
#define CRC16_INIT 0xFFFF

/***macro_typedef.h**/
/*轴相关宏定义*/

#define AX_X 0  // x轴
#define AX_Y 1  // y轴
#define AX_Z 2  // z轴

#define AX_ROLL AX_X   // roll轴
#define AX_PITCH AX_Y  // pitch轴
#define AX_YAW AX_Z    // yaw轴

/***macro_typedef.h**/

/***usb_debug***/
extern void ModifyDebugDataPackage(uint8_t index, float data, const char * name);
/***usb_debug***/
#define CheckDurationAndSend(send_name)                                                  \
    do {                                                                                 \
        if ((HAL_GetTick() - LAST_SEND_TIME.send_name) >= SEND_DURATION_##send_name) {   \
            LAST_SEND_TIME.send_name = HAL_GetTick();                                    \
            UsbSend##send_name##Data();                                                  \
        }                                                                                \
    } while (0)


// Variable Declarations
static uint8_t USB_RX_BUF[USB_RX_DATA_SIZE];

static const Imu_t * IMU;
static const ChassisSpeedVector_t * FDB_SPEED_VECTOR;

// 判断USB连接状态用到的一些变量
static bool USB_OFFLINE = true;
static uint32_t RECEIVE_TIME = 0;
static uint32_t LATEST_RX_TIMESTAMP = 0;
static uint32_t CONTINUE_RECEIVE_CNT = 0;

// 数据发送结构体
// clang-format off
//static SendDataMode_s		 SEND_DATA_MODE;
static SendDataDebug_s       SEND_DATA_DEBUG;
static SendDataImu_s         SEND_DATA_IMU;
static SendDataRobotStateInfo_s   SEND_DATA_ROBOT_STATE_INFO;
static SendDataEvent_s       SEND_DATA_EVENT;
static SendDataPidDebug_s    SEND_DATA_PID;
static SendDataAllRobotHp_s  SEND_DATA_ALL_ROBOT_HP;
static SendDataGameStatus_s  SEND_DATA_GAME_STATUS;
static SendDataRobotMotion_s SEND_ROBOT_MOTION_DATA;
static SendDataGroundRobotPosition_s SEND_GROUND_ROBOT_POSITION_DATA;
static SendDataRfidStatus_s  SEND_RFID_STATUS_DATA;
static SendDataRobotStatus_s SEND_ROBOT_STATUS_DATA;
static SendDataJointState_s  SEND_JOINT_STATE_DATA;
//新增云台
//ReceiveJointState
//static SendJointState3Data_s  SEND_JOINTSTATE3_DATA;
static SendDataBuff_s        SEND_BUFF_DATA;
Vision_send_t  SendPacketVision;
VisionRecvData_t ReceivedPacketVision;
static Game_Status_t SEND_GAMESTATE_DATA;
//static Robot_status_t SEND_ROBOSTATE_DATA;
static Rfid_status_t SEND_RFID_DATA;
// clang-format on
static SendDataRobotStatus_s SEND_ROBOSTATE_DATA;
// 数据接收结构体
extern ReceiveDataRobotCmd_s RECEIVE_ROBOT_CMD_DATA;
static ReceiveDataPidDebug_s RECEIVE_PID_DEBUG_DATA;
static ReceiveDataVirtualRc_s RECEIVE_VIRTUAL_RC_DATA;
 
//遥控器结构体 
//RC_ctrl_t*RCData; 
 Rcdata_t RCData;
// 机器人控制指令数据
RobotCmdData_t ROBOT_CMD_DATA; 
// 发送数据间隔时间
typedef struct
{
    uint32_t Debug;
    uint32_t Imu;
    uint32_t RobotStateInfo;
    uint32_t Event;
    uint32_t Pid;
    uint32_t AllRobotHp;
    uint32_t GameStatus;
    uint32_t RobotMotion;
    uint32_t GroundRobotPosition;
    uint32_t RfidStatus;
    uint32_t RobotStatus;
    uint32_t JointState;
    uint32_t Buff;
		uint32_t GameStateInfo;
		uint32_t RobotState;
		uint32_t Rfid;
		uint32_t Mode;//姿态转换模式
//	uint32_t JointState3;//新增云台
} LastSendTime_t;
static LastSendTime_t LAST_SEND_TIME;

/*******************************************************************************/
/* Main Function                                                               */
/*******************************************************************************/

static void UsbSendData(void);
static void UsbReceiveData(void);
static void UsbInit(void);

/*******************************************************************************/
/* Send Function                                                               */
/*******************************************************************************/

//static void UsbSendModeData(void);//姿态转换
static void UsbSendDebugData(void);
static void UsbSendImuData(void);
static void UsbSendGameStateInfoData(void);
static void UsbSendRobotStateData(void);
// static void UsbSendPIdDebugData(void);
static void UsbSendRfidData(void);
static void UsbSendGameStatusData(void);
static void UsbSendRobotMotionData(void);
static void UsbSendGroundRobotPositionData(void);
static void UsbSendRfidStatusData(void);
static void UsbSendRobotStatusData(void);
static void UsbSendJointStateData(void);
//static void UsbSendJointState3Data(void);
static void UsbSendBuffData(void);
	
//static void handleNavigationData(uint8_t *data);
//static void handleAutoAimData(uint8_t *data);
/*******************************************************************************/
/* Receive Function                                                            */
/*******************************************************************************/

static void GetCmdData(void);

/******************************************************************/
/* Task                                                           */
/******************************************************************/




/******************************************************************/
//姿态转换
uint8_t gimbal_mode_changed;
uint8_t gimbal_mode=0;
//uint8_t gimbal_mode=2;



uint8_t usb_tx_buf[APP_TX_DATA_SIZE];
 uint8_t usb_rx_buf[APP_RX_DATA_SIZE];
static uint8_t usb_buf[256];
 ReceivedPacketTwist_s ReceivedPacketTwist;
 Vision_send_t SendPacketVision;
 VisionRecvData_t ReceivedPacketVision;
static SendPacketAllRobotHP_s SendPacketAllRobotHP;
static SendPacketGameStatus_s SendPacketGameStatus;
static SendPacketRobotStatus_s SendPacketRobotStatus;
const fp32 *gimbal_INT_gyro_angle_point;
static InputPCData_s InputPCData;
static OutputPCData_s OutputPCData;
static uint8_t USB_SEND_STATE;
ReceivedPacketTwist_s Navigation_speed_set;
SendNavigation_t SendPacketNavigstion;
uint8_t vision_data_ready = 0;
uint8_t navigation_data_ready = 0;
extern vision_state_t vision_statee;

// Function Prototypes
static void usb_send_vision(void);
void robot_hurt_event(void);
static void usb_send_navigation(void);
//static void usb_send_AllRobotHP(void);
static void usb_send_GameStatus(void);
static void usb_send_RobotStatus(void);
static void usb_send_outputPC(void);
static void usb_receive_navigation(ReceivedPacketTwist_s *ReceivedPacketTwist);
static void usb_receive(void);
static void char_to_uint(uint8_t *word, const char *str);
static void usb_printf(const char *fmt, ...);
uint16_t Get_CRC16_Check_Sum(const uint8_t *pchMessage, uint32_t dwLength, uint16_t wCRC);
static uint32_t Verify_CRC16_Check_Sum(const uint8_t *pchMessage, uint32_t dwLength);
static void Append_CRC16_Check_Sum(void *pchMessage, uint32_t dwLength, int dataType);
//extern shoot_data_t shoot_data;

/******************************************************************/

/**
 * @brief      USB任务主函数
 * @param[in]  argument: 任务参数
 * @retval     None
 */
void usb_task(void const * argument)
{
    MX_USB_DEVICE_Init();

    vTaskDelay(10);  //等待USB设备初始化完成
    UsbInit();

    while (1) {
        UsbSendData();
        UsbReceiveData();
		robot_hurt_event();
        GetCmdData();
//		chassis_state();

        if (HAL_GetTick() - RECEIVE_TIME > USB_OFFLINE_THRESHOLD) {
            USB_OFFLINE = true;
            CONTINUE_RECEIVE_CNT = 0;
        } else if (CONTINUE_RECEIVE_CNT > USB_CONNECT_CNT) {
            USB_OFFLINE = false;
        } else {
            CONTINUE_RECEIVE_CNT++;
        }

        vTaskDelay(USB_TASK_CONTROL_TIME);

#if INCLUDE_uxTaskGetStackHighWaterMark
        usb_high_water = uxTaskGetStackHighWaterMark(NULL);
#endif
    }
}

/*******************************************************************************/
/* Main Function                                                               */
/*******************************************************************************/

/**
 * @brief      USB初始化
 * @param      None
 * @retval     None
 */
static void UsbInit(void)
{
    // 订阅数据
    //IMU = Subscribe(IMU_NAME);                             // 获取IMU数据指针
	
//    FDB_SPEED_VECTOR = Subscribe(CHASSIS_FDB_SPEED_NAME);  // 获取底盘速度矢量指针

    // 数据置零
    memset(&LAST_SEND_TIME, 0, sizeof(LastSendTime_t));
    memset(&RECEIVE_ROBOT_CMD_DATA, 0, sizeof(ReceiveDataRobotCmd_s));
    memset(&RECEIVE_PID_DEBUG_DATA, 0, sizeof(ReceiveDataPidDebug_s));
    memset(&RECEIVE_VIRTUAL_RC_DATA, 0, sizeof(ReceiveDataVirtualRc_s));
    memset(&ROBOT_CMD_DATA, 0, sizeof(RobotCmdData_t));
	memset(&SEND_JOINT_STATE_DATA,0,sizeof(SendDataJointState_s));
	//新增云台
//	memset(&SEND_JOINTSTATE3_DATA,0,sizeof(SendJointState3Data_s));
    /*******************************************************************************/
    /* Serial                                                                     */
    /*******************************************************************************/
    
    // 1.初始化调试数据包
    // 帧头部分
    SEND_DATA_DEBUG.frame_header.sof = SEND_SOF;
    SEND_DATA_DEBUG.frame_header.len = (uint8_t)(sizeof(SendDataDebug_s) - 6);
    SEND_DATA_DEBUG.frame_header.id = DEBUG_DATA_SEND_ID;
    append_CRC8_check_sum(  // 添加帧头 CRC8 校验位
        (uint8_t *)(&SEND_DATA_DEBUG.frame_header), sizeof(SEND_DATA_DEBUG.frame_header));
    // 数据部分
    for (uint8_t i = 0; i < DEBUG_PACKAGE_NUM; i++) {
        SEND_DATA_DEBUG.packages[i].type = 0;
        SEND_DATA_DEBUG.packages[i].name[0] = '\0';
    }
    
    // 2.初始化姿态转换数据包
//	SEND_DATA_MODE.frame_header.sof = SEND_SOF;
//	SEND_DATA_MODE.frame_header.len = (uint8_t)(sizeof(SendDataMode_s) - 6);
//	SEND_DATA_MODE.frame_header.id = MODE_DATA_SEND_ID;
//	append_CRC8_check_sum(  // 添加帧头 CRC8 校验位
//        (uint8_t *)(&SEND_DATA_MODE.frame_header), sizeof(SEND_DATA_MODE.frame_header));
	
	//初始化IMU数据包
    SEND_DATA_IMU.frame_header.sof = SEND_SOF;
    SEND_DATA_IMU.frame_header.len = (uint8_t)(sizeof(SendDataImu_s) - 6);
    SEND_DATA_IMU.frame_header.id = IMU_DATA_SEND_ID;
    append_CRC8_check_sum(  // 添加帧头 CRC8 校验位
        (uint8_t *)(&SEND_DATA_IMU.frame_header), sizeof(SEND_DATA_IMU.frame_header));
		
		//初始化比赛状态数据包
		SEND_DATA_GAME_STATUS.frame_header.sof = SEND_SOF;
		SEND_DATA_GAME_STATUS.frame_header.len = (uint8_t)(sizeof(SendDataGameStatus_s) - 6);
		SEND_DATA_GAME_STATUS.frame_header.id = GAME_STATUS_SEND_ID;
    append_CRC8_check_sum(  // 添加帧头 CRC8 校验位
        (uint8_t *)(&SEND_DATA_GAME_STATUS.frame_header), sizeof(SEND_DATA_GAME_STATUS.frame_header));
		
		//初始化机器人状态数据包
		SEND_ROBOSTATE_DATA.frame_header.sof = SEND_SOF;
		SEND_ROBOSTATE_DATA.frame_header.len = (uint8_t)(sizeof(SendDataRobotStatus_s) - 6);
		SEND_ROBOSTATE_DATA.frame_header.id = ROBOT_STATUS_SEND_ID;
    append_CRC8_check_sum(  // 添加帧头 CRC8 校验位
        (uint8_t *)(&SEND_ROBOSTATE_DATA.frame_header), sizeof(SEND_ROBOSTATE_DATA.frame_header));
				
		//初始化RFID数据包
		SEND_ROBOT_MOTION_DATA.frame_header.sof = SEND_SOF;
		SEND_ROBOT_MOTION_DATA.frame_header.len = (uint8_t)(sizeof(SendDataRobotMotion_s) - 6);
		SEND_ROBOT_MOTION_DATA.frame_header.id = ROBOT_MOTION_DATA_SEND_ID;
    append_CRC8_check_sum(  // 添加帧头 CRC8 校验位
        (uint8_t *)(&SEND_ROBOT_MOTION_DATA.frame_header), sizeof(SEND_ROBOT_MOTION_DATA.frame_header));
				
		SEND_RFID_DATA.frame_header.sof = SEND_SOF;
		SEND_RFID_DATA.frame_header.len = (uint8_t)(sizeof(Rfid_status_t) - 6);
		SEND_RFID_DATA.frame_header.id = RFID_SEND_ID;
    append_CRC8_check_sum(  // 添加帧头 CRC8 校验位
        (uint8_t *)(&SEND_RFID_DATA.frame_header), sizeof(SEND_RFID_DATA.frame_header));
		
		//初始化云台状态数据包
		SEND_JOINT_STATE_DATA.frame_header.sof = SEND_SOF;
		SEND_JOINT_STATE_DATA.frame_header.len = (uint8_t)(sizeof(SendDataJointState_s) - 6);
		SEND_JOINT_STATE_DATA.frame_header.id  = JOINT_STATE_SEND_ID;
	append_CRC8_check_sum(
		(uint8_t *)&SEND_JOINT_STATE_DATA.frame_header,sizeof(SEND_JOINT_STATE_DATA.frame_header));
		
//		//初始化新云台状态数据包
//		SEND_JOINTSTATE3_DATA.frame_header.sof=SEND_SOF;
//		SEND_JOINTSTATE3_DATA.frame_header.len=(uint8_t)(sizeof(SendJointState3Data_s)-6);
//		SEND_JOINTSTATE3_DATA.frame_header.id=JOINT_STATE3_SEND_ID;
//	append_CRC8_check_sum(	// 添加帧头 CRC8 校验位
//		(uint8_t *)(&SEND_JOINTSTATE3_DATA.frame_header), sizeof(SEND_JOINTSTATE3_DATA.frame_header));
		
		 
		
		
//		//初始化自瞄
//		SendPacketVision.header = AutoAim_SOF;
    /*******************************************************************************/
    /* Referee                                                                     */
    /*******************************************************************************/

}   

/**
 * @brief      用USB发送数据
 * @param      None
 * @retval     None
 */
uint8_t sentry_hurting;
void robot_hurt_event(void)
{
    static uint16_t last_HP = 0;         // 上一次血量
    static uint32_t hurt_time = 0;       // 受伤发生时间（用于延时）
    static uint8_t hurting = 0;          // 正在受伤延时中

//    uint16_t current_HP = robot_state.current_HP;  // 当前血量
	  uint16_t current_HP = 300;
    // 初次赋值
    if (last_HP == 0)
    {
        last_HP = current_HP;
        return;
    }

    // 判断是否受伤
    if (current_HP < last_HP)
    {
        sentry_hurting = 1;
        hurt_time = HAL_GetTick();  // 记录受伤时间
        hurting = 1;
    }

    // 延时500ms后取消受伤状态
    if (hurting && (HAL_GetTick() - hurt_time >= 5000))
    {
        sentry_hurting = 0;
        hurting = 0;
    }

    last_HP = current_HP;  // 更新上一次血量
}


static void UsbSendData(void)
{
    // 发送Debug数据
    //CheckDurationAndSend(Debug);
	//vTaskDelay(USB_TASK_CONTROL_TIME);
    // 发送Imu数据
    //CheckDurationAndSend(Imu);
	

		CheckDurationAndSend(GameStatus);
	
	
		CheckDurationAndSend(RobotState);
	
		CheckDurationAndSend(Rfid);
	
		CheckDurationAndSend(Imu);
	
//		CheckDurationAndSend(Mode);
//		CheckDurationAndSend(RobotMotion);
	
	
	
	 //vTaskDelay(USB_TASK_CONTROL_TIME);
    // 发送RobotStateInfo数据
    //CheckDurationAndSend(RobotStateInfo);
//    // 发送Event数据
//    CheckDurationAndSend(Event);
//    // 发送PidDebug数据
//    // CheckDurationAndSend(Pid);
//    // 发送AllRobotHp数据
//    CheckDurationAndSend(AllRobotHp); 
//    // 发送GameStatus数据
//    CheckDurationAndSend(GameStatus);
//    // 发送RobotMotion数据

//    // 发送GroundRobotPosition数据
//    CheckDurationAndSend(GroundRobotPosition);
//    // 发送RfidStatus数据
//    CheckDurationAndSend(RfidStatus);
//    // 发送RobotStatus数据
//    CheckDurationAndSend(RobotStatus);
    // 发送JointState数据
    CheckDurationAndSend(JointState);
//	CheckDurationAndSend(JointState3);
//    // 发送Buff数据
//    CheckDurationAndSend(Buff);
}
   
/**
 * @brief      USB接收数据
 * @param      None
 * @retval     None
 */
static void UsbReceiveData(void)
{
    static uint32_t len = USB_RECEIVE_LEN;
    static uint8_t * rx_data_start_address = USB_RX_BUF;  // 接收数据包时存放于缓存区的起始位置
    static uint8_t * rx_data_end_address;  // 接收数据包时存放于缓存区的结束位置
    uint8_t * sof_address = USB_RX_BUF;

    // 计算数据包的结束位置
    rx_data_end_address = rx_data_start_address + USB_RECEIVE_LEN;
    // 读取数据
    USB_Receive(rx_data_start_address, &len);  // Read data into the buffer

    while (sof_address <= rx_data_end_address) {  // 解析缓冲区中的所有数据包
        // 寻找帧头位置
        while (*(sof_address) != RECEIVE_SOF && (sof_address <= rx_data_end_address)) {
            sof_address++;
        }
        // 判断是否超出接收数据范围
        if (sof_address > rx_data_end_address) {
            break;  // 退出循环
        }
        // 检查CRC8校验
        bool crc8_ok = verify_CRC8_check_sum(sof_address, HEADER_SIZE);
        if (crc8_ok) {
            uint8_t data_len = sof_address[1];
            uint8_t data_id = sof_address[2];
            // 检查整包CRC16校验 4: header size, 2: crc16 size
            bool crc16_ok = verify_CRC16_check_sum(sof_address, 4 + data_len + 2);
            if (crc16_ok) {
                switch (data_id) {
                    case ROBOT_CMD_DATA_RECEIVE_ID: {
                        memcpy(&RECEIVE_ROBOT_CMD_DATA, sof_address, sizeof(ReceiveDataRobotCmd_s));
//						memset(ReceiveDataRobotCmd_s,0,sizeof(ReceiveDataRobotCmd_s));
                    } break;
                    case PID_DEBUG_DATA_RECEIVE_ID: {
                        memcpy(&RECEIVE_PID_DEBUG_DATA, sof_address, sizeof(ReceiveDataPidDebug_s));
                    } break;
                    case VIRTUAL_RC_DATA_RECEIVE_ID: {
                        memcpy(
                            &RECEIVE_VIRTUAL_RC_DATA, sof_address, sizeof(ReceiveDataVirtualRc_s));
                    } break;
                    default:
                        break;
                }
                if (*((uint32_t *)(&sof_address[4])) > LATEST_RX_TIMESTAMP) {
                    LATEST_RX_TIMESTAMP = *((uint32_t *)(&sof_address[4]));
                    RECEIVE_TIME = HAL_GetTick();
                }
            }
            sof_address += (data_len + HEADER_SIZE + 2);
        } else {  //CRC8校验失败，移动到下一个字节
            sof_address++;
        }
    }
    // 更新下一次接收数据的起始位置
    if (sof_address > rx_data_start_address + USB_RECEIVE_LEN) {
        // 缓冲区中没有剩余数据，下次接收数据的起始位置为缓冲区的起始位置
        rx_data_start_address = USB_RX_BUF;
    } else {
        uint16_t remaining_data_len = USB_RECEIVE_LEN - (sof_address - rx_data_start_address);
        // 缓冲区中有剩余数据，下次接收数据的起始位置为缓冲区中剩余数据的起始位置
        rx_data_start_address = USB_RX_BUF + remaining_data_len;
        // 将剩余数据移到缓冲区的起始位置
        memcpy(USB_RX_BUF, sof_address, remaining_data_len);
    }
}

const uint16_t W_CRC_TABLE[256] = {
  0x0000, 0x1189, 0x2312, 0x329b, 0x4624, 0x57ad, 0x6536, 0x74bf, 0x8c48, 0x9dc1, 0xaf5a, 0xbed3,
  0xca6c, 0xdbe5, 0xe97e, 0xf8f7, 0x1081, 0x0108, 0x3393, 0x221a, 0x56a5, 0x472c, 0x75b7, 0x643e,
  0x9cc9, 0x8d40, 0xbfdb, 0xae52, 0xdaed, 0xcb64, 0xf9ff, 0xe876, 0x2102, 0x308b, 0x0210, 0x1399,
  0x6726, 0x76af, 0x4434, 0x55bd, 0xad4a, 0xbcc3, 0x8e58, 0x9fd1, 0xeb6e, 0xfae7, 0xc87c, 0xd9f5,
  0x3183, 0x200a, 0x1291, 0x0318, 0x77a7, 0x662e, 0x54b5, 0x453c, 0xbdcb, 0xac42, 0x9ed9, 0x8f50,
  0xfbef, 0xea66, 0xd8fd, 0xc974, 0x4204, 0x538d, 0x6116, 0x709f, 0x0420, 0x15a9, 0x2732, 0x36bb,
  0xce4c, 0xdfc5, 0xed5e, 0xfcd7, 0x8868, 0x99e1, 0xab7a, 0xbaf3, 0x5285, 0x430c, 0x7197, 0x601e,
  0x14a1, 0x0528, 0x37b3, 0x263a, 0xdecd, 0xcf44, 0xfddf, 0xec56, 0x98e9, 0x8960, 0xbbfb, 0xaa72,
  0x6306, 0x728f, 0x4014, 0x519d, 0x2522, 0x34ab, 0x0630, 0x17b9, 0xef4e, 0xfec7, 0xcc5c, 0xddd5,
  0xa96a, 0xb8e3, 0x8a78, 0x9bf1, 0x7387, 0x620e, 0x5095, 0x411c, 0x35a3, 0x242a, 0x16b1, 0x0738,
  0xffcf, 0xee46, 0xdcdd, 0xcd54, 0xb9eb, 0xa862, 0x9af9, 0x8b70, 0x8408, 0x9581, 0xa71a, 0xb693,
  0xc22c, 0xd3a5, 0xe13e, 0xf0b7, 0x0840, 0x19c9, 0x2b52, 0x3adb, 0x4e64, 0x5fed, 0x6d76, 0x7cff,
  0x9489, 0x8500, 0xb79b, 0xa612, 0xd2ad, 0xc324, 0xf1bf, 0xe036, 0x18c1, 0x0948, 0x3bd3, 0x2a5a,
  0x5ee5, 0x4f6c, 0x7df7, 0x6c7e, 0xa50a, 0xb483, 0x8618, 0x9791, 0xe32e, 0xf2a7, 0xc03c, 0xd1b5,
  0x2942, 0x38cb, 0x0a50, 0x1bd9, 0x6f66, 0x7eef, 0x4c74, 0x5dfd, 0xb58b, 0xa402, 0x9699, 0x8710,
  0xf3af, 0xe226, 0xd0bd, 0xc134, 0x39c3, 0x284a, 0x1ad1, 0x0b58, 0x7fe7, 0x6e6e, 0x5cf5, 0x4d7c,
  0xc60c, 0xd785, 0xe51e, 0xf497, 0x8028, 0x91a1, 0xa33a, 0xb2b3, 0x4a44, 0x5bcd, 0x6956, 0x78df,
  0x0c60, 0x1de9, 0x2f72, 0x3efb, 0xd68d, 0xc704, 0xf59f, 0xe416, 0x90a9, 0x8120, 0xb3bb, 0xa232,
  0x5ac5, 0x4b4c, 0x79d7, 0x685e, 0x1ce1, 0x0d68, 0x3ff3, 0x2e7a, 0xe70e, 0xf687, 0xc41c, 0xd595,
  0xa12a, 0xb0a3, 0x8238, 0x93b1, 0x6b46, 0x7acf, 0x4854, 0x59dd, 0x2d62, 0x3ceb, 0x0e70, 0x1ff9,
  0xf78f, 0xe606, 0xd49d, 0xc514, 0xb1ab, 0xa022, 0x92b9, 0x8330, 0x7bc7, 0x6a4e, 0x58d5, 0x495c,
  0x3de3, 0x2c6a, 0x1ef1, 0x0f78};

uint16_t Get_CRC16_Check_Sum(const uint8_t *pchMessage, uint32_t dwLength, uint16_t wCRC)
{
  uint8_t ch_data;
  if (pchMessage == NULL)
      return 0xFFFF;
  while (dwLength--)
  {
      ch_data = *pchMessage++;
      (wCRC) =
          ((uint16_t)(wCRC) >> 8) ^ W_CRC_TABLE[((uint16_t)(wCRC) ^ (uint16_t)(ch_data)) & 0x00ff];
  }
  return wCRC;
}

uint32_t Verify_CRC16_Check_Sum(const uint8_t *pchMessage, uint32_t dwLength)
{
  uint16_t w_expected = 0;
  if ((pchMessage == NULL) || (dwLength <= 2))
    return false;
  w_expected = Get_CRC16_Check_Sum(pchMessage, dwLength - 2, CRC16_INIT); // dwLength - 2 ->dwLength - 4
  return (
    (w_expected & 0xff) == pchMessage[dwLength - 2] &&
    ((w_expected >> 8) & 0xff) == pchMessage[dwLength - 1]);
}




/*******************************************************************************/
/* Send Function                                                               */
/*******************************************************************************/



void chassis_state(void)
{
	if(vision_statee.vision_state)
	{
		RECEIVE_ROBOT_CMD_DATA.data.speed_vector.vx = 0;
		RECEIVE_ROBOT_CMD_DATA.data.speed_vector.vy = 0;
		RECEIVE_ROBOT_CMD_DATA.data.speed_vector.wz = 0;
	}
	else if(RECEIVE_ROBOT_CMD_DATA.data.speed_vector.stop == true)
	{
		RECEIVE_ROBOT_CMD_DATA.data.speed_vector.vx = 0;
		RECEIVE_ROBOT_CMD_DATA.data.speed_vector.vy = 0;
		osDelay(1000);
	}
}






/**
 * @brief 发送DEBUG数据
 * @param duration 发送周期
 */
static void UsbSendDebugData(void)
{
    SEND_DATA_DEBUG.time_stamp = HAL_GetTick();
    append_CRC16_check_sum((uint8_t *)&SEND_DATA_DEBUG, sizeof(SendDataDebug_s));
    USB_Transmit((uint8_t *)&SEND_DATA_DEBUG, sizeof(SendDataDebug_s));
}

/**
 * @brief 发送MODE数据
 * @param duration 发送周期
 */
//static void UsbSendModeData(void)
//{
//	map_data.intention=gimbal_mode;
////	if(gimbal_mode_changed)
////	{	
//	    SEND_DATA_MODE.time_stamp = HAL_GetTick();
//	
//		SEND_DATA_MODE.data.mode1=(gimbal_mode == 1) ? 1 : 0;
//		SEND_DATA_MODE.data.mode2=(gimbal_mode == 2) ? 2 : 0;
//		SEND_DATA_MODE.data.mode3=(gimbal_mode == 3) ? 3 : 0;
//		
//		append_CRC16_check_sum((uint8_t *)&SEND_DATA_MODE, sizeof(SendDataMode_s));
//		USB_Transmit((uint8_t *)&SEND_DATA_MODE, sizeof(SendDataMode_s));
//		 
////		gimbal_mode_changed=0;
////	}
//}	

/**
 * @brief 发送IMU数据
 * @param duration 发送周期
 */
static void UsbSendImuData(void)
{
//    if (IMU == NULL) {
//        return;
//    }
    gimbal_INT_gyro_angle_point = get_INS_angle_point(); // 获取云台IMU欧拉角：0:yaw, 1:pitch, 2:roll（弧度）

    SEND_DATA_IMU.time_stamp = HAL_GetTick();

    SEND_DATA_IMU.data.yaw = gimbal_INT_gyro_angle_point[0];
    SEND_DATA_IMU.data.pitch = gimbal_INT_gyro_angle_point[1];
    SEND_DATA_IMU.data.roll = 5;

    SEND_DATA_IMU.data.yaw_vel = 6;
    SEND_DATA_IMU.data.pitch_vel = 7;
    SEND_DATA_IMU.data.roll_vel = 8;

    append_CRC16_check_sum((uint8_t *)&SEND_DATA_IMU, sizeof(SendDataImu_s));
    USB_Transmit((uint8_t *)&SEND_DATA_IMU, sizeof(SendDataImu_s));
}




static void UsbSendGameStateInfoData(void)
{
		SEND_GAMESTATE_DATA.Game_progress =  game_state.game_progress;
		SEND_GAMESTATE_DATA.Game_type = game_state.game_type;
		SEND_GAMESTATE_DATA.Stage_remain_time = game_state.stage_remain_time;//300;
		SEND_GAMESTATE_DATA.syncTimeStamp = game_state.SyncTimeStamp;


    append_CRC16_check_sum((uint8_t *)&SEND_GAMESTATE_DATA, sizeof(Game_Status_t));
    USB_Transmit((uint8_t *)&SEND_GAMESTATE_DATA, sizeof(Game_Status_t));
}


/**
 * @brief 发送事件数据
 * @param duration 发送周期
 */
uint8_t  mode;
static void UsbSendRobotStateData(void)
{
		SEND_ROBOSTATE_DATA.data.robot_id  = robot_state.robot_id;
		SEND_ROBOSTATE_DATA.data.robot_level  = robot_state.robot_level;
		SEND_ROBOSTATE_DATA.data.current_up  = robot_state.current_HP;
		SEND_ROBOSTATE_DATA.data.maximum_hp  = robot_state.maximum_HP;
		SEND_ROBOSTATE_DATA.data.projectile_allowance_17mm = projectile_allowance.projectile_allowance_17mm;
//		SEND_ROBOSTATE_DATA.data.robot_mode=0;
//		if(RCData.key.v&(KEY_PRESSED_OFFSET_V))
//		{
//			SEND_ROBOSTATE_DATA.data.robot_mode=0;
//			gimbal_mode=0;
//		}
//		if(RCData.key.v&(KEY_PRESSED_OFFSET_B))
//		{
//			SEND_ROBOSTATE_DATA.data.robot_mode=1;
//			gimbal_mode=1;
//		}
//		if(RCData.key .v&(KEY_PRESSED_OFFSET_G))
//		{
//			SEND_ROBOSTATE_DATA.data.robot_mode=2;
//			gimbal_mode=2;
//		}
		
    append_CRC16_check_sum((uint8_t *)&SEND_ROBOSTATE_DATA, sizeof(SendDataRobotStatus_s));
    USB_Transmit((uint8_t *)&SEND_ROBOSTATE_DATA, sizeof(SendDataRobotStatus_s));
}

/**
 * @brief 发送PidDubug数据
 * @param duration 发送周期
 */
// static void UsbSendPidDebugData(void)
// {
//     SEND_DATA_PID.time_stamp = HAL_GetTick();
//     append_CRC16_check_sum((uint8_t *)&SEND_DATA_PID, sizeof(SendDataPidDebug_s));
// }

/**
 * @brief 发送全场机器人hp信息数据
 * @param duration 发送周期
 */
static void UsbSendRfidData(void)
{
	SEND_RFID_DATA.Rfid_status = robot_rfid.rfid_status;

    append_CRC16_check_sum((uint8_t *)&SEND_RFID_DATA, sizeof(Rfid_status_t));
    USB_Transmit((uint8_t *)&SEND_RFID_DATA, sizeof(Rfid_status_t));
}

/**
 * @brief 发送比赛状态数据
 * @param duration 发送周期
 */
static void UsbSendGameStatusData(void)
{
    SEND_DATA_GAME_STATUS.time_stamp = HAL_GetTick();

    SEND_DATA_GAME_STATUS.data.game_progress = game_state.game_progress;
//	SEND_DATA_GAME_STATUS.data.game_progress=0x04;
    SEND_DATA_GAME_STATUS.data.stage_remain_time = game_state.stage_remain_time;

    append_CRC16_check_sum((uint8_t *)&SEND_DATA_GAME_STATUS, sizeof(SendDataGameStatus_s));
    USB_Transmit((uint8_t *)&SEND_DATA_GAME_STATUS, sizeof(SendDataGameStatus_s));
}

/**
 * @brief 发送机器人运动数据
 * @param duration 发送周期
 */
static void UsbSendRobotMotionData(void)
{
//    if (FDB_SPEED_VECTOR == NULL) {
//        return;
//    }
    SEND_ROBOT_MOTION_DATA.time_stamp = HAL_GetTick();
    SEND_ROBOT_MOTION_DATA.data.speed_vector.vx = 0;//FDB_SPEED_VECTOR->vx;
    SEND_ROBOT_MOTION_DATA.data.speed_vector.vy = 0;//FDB_SPEED_VECTOR->vy;
    SEND_ROBOT_MOTION_DATA.data.speed_vector.wz = 0;//FDB_SPEED_VECTOR->wz;

    append_CRC16_check_sum((uint8_t *)&SEND_ROBOT_MOTION_DATA, sizeof(SendDataRobotMotion_s));
    USB_Transmit((uint8_t *)&SEND_ROBOT_MOTION_DATA, sizeof(SendDataRobotMotion_s));
}

/**
 * @brief 发送地面机器人位置数据
 * @param duration 发送周期
 */
static void UsbSendGroundRobotPositionData(void)
{
    SEND_GROUND_ROBOT_POSITION_DATA.time_stamp = HAL_GetTick();
    append_CRC16_check_sum((uint8_t *)&SEND_GROUND_ROBOT_POSITION_DATA, sizeof(SendDataGroundRobotPosition_s));
    USB_Transmit((uint8_t *)&SEND_GROUND_ROBOT_POSITION_DATA, sizeof(SendDataGroundRobotPosition_s));
}

/**
 * @brief 发送RFID状态数据
 * @param duration 发送周期
 */
static void UsbSendRfidStatusData(void)
{
    SEND_RFID_STATUS_DATA.time_stamp = HAL_GetTick();
    append_CRC16_check_sum((uint8_t *)&SEND_RFID_STATUS_DATA, sizeof(SendDataRfidStatus_s));
    USB_Transmit((uint8_t *)&SEND_RFID_STATUS_DATA, sizeof(SendDataRfidStatus_s));
}

/**
 * @brief 发送机器人状态数据
 * @param duration 发送周期
 */ 
static void UsbSendRobotStatusData(void)
{
    SEND_ROBOT_STATUS_DATA.time_stamp = HAL_GetTick();

    append_CRC16_check_sum((uint8_t *)&SEND_ROBOT_STATUS_DATA, sizeof(SendDataRobotStatus_s));
    USB_Transmit((uint8_t *)&SEND_ROBOT_STATUS_DATA, sizeof(SendDataRobotStatus_s));
}

/**
 * @brief 发送云台状态数据
 * @param duration 发送周期
 */

static void UsbSendJointStateData(void)
{
    SEND_JOINT_STATE_DATA.time_stamp = HAL_GetTick();
	
	float big_yaw   = gimbal_INT_gyro_angle_point[0];   // 待实现
    float small_yaw = gimbal_INT_gyro_angle_point[0];
    float pitch     = gimbal_INT_gyro_angle_point[1];
//    SEND_JOINT_STATE_DATA.data.pitch = CmdGimbalJointState(AX_PITCH);
//    SEND_JOINT_STATE_DATA.data.yaw = CmdGimbalJointState(AX_YAW);
    SEND_JOINT_STATE_DATA.data.pitch=gimbal_INT_gyro_angle_point[1];//pitch
	SEND_JOINT_STATE_DATA.data.big_yaw=gimbal_INT_gyro_angle_point[0];//yaw
	SEND_JOINT_STATE_DATA.data.small_yaw=gimbal_INT_gyro_angle_point[0];//yaw

	append_CRC16_check_sum((uint8_t *)&SEND_JOINT_STATE_DATA, sizeof(SendDataJointState_s));
    USB_Transmit((uint8_t *)&SEND_JOINT_STATE_DATA, sizeof(SendDataJointState_s));

}

/**
 * @brief 发送机器人增益和底盘能量数据
 * @param duration 发送周期
 */
static void UsbSendBuffData(void)
{
    SEND_BUFF_DATA.time_stamp = HAL_GetTick();
    append_CRC16_check_sum((uint8_t *)&SEND_BUFF_DATA, sizeof(SendDataBuff_s));
    USB_Transmit((uint8_t *)&SEND_BUFF_DATA, sizeof(SendDataBuff_s));
}
/*******************************************************************************/
/* Receive Function                                                            */
/*******************************************************************************/
uint8_t vwz=0;
static void GetCmdData(void)
{
    ROBOT_CMD_DATA.speed_vector.vx = -RECEIVE_ROBOT_CMD_DATA.data.speed_vector.vx;
    ROBOT_CMD_DATA.speed_vector.vy = RECEIVE_ROBOT_CMD_DATA.data.speed_vector.vy;
    ROBOT_CMD_DATA.speed_vector.wz = RECEIVE_ROBOT_CMD_DATA.data.speed_vector.wz;

    ROBOT_CMD_DATA.chassis.yaw = RECEIVE_ROBOT_CMD_DATA.data.chassis.yaw;
    ROBOT_CMD_DATA.chassis.pitch = RECEIVE_ROBOT_CMD_DATA.data.chassis.pitch;
    ROBOT_CMD_DATA.chassis.roll = RECEIVE_ROBOT_CMD_DATA.data.chassis.roll;
    ROBOT_CMD_DATA.chassis.leg_length = RECEIVE_ROBOT_CMD_DATA.data.chassis.leg_lenth;

    ROBOT_CMD_DATA.gimbal.yaw = RECEIVE_ROBOT_CMD_DATA.data.gimbal.yaw;
    ROBOT_CMD_DATA.gimbal.pitch = RECEIVE_ROBOT_CMD_DATA.data.gimbal.pitch;

    ROBOT_CMD_DATA.shoot.fire = RECEIVE_ROBOT_CMD_DATA.data.shoot.fire;
    ROBOT_CMD_DATA.shoot.fric_on = RECEIVE_ROBOT_CMD_DATA.data.shoot.fric_on;
	
	ROBOT_CMD_DATA.tracking.tracking = RECEIVE_ROBOT_CMD_DATA.data.tracking.tracking;
	//姿态切换模式
	ROBOT_CMD_DATA.posture_mode = (uint8_t)RECEIVE_ROBOT_CMD_DATA.data.speed_vector.mode;
	//起伏路段标志位
	ROBOT_CMD_DATA.custom_flag.custom_flag = RECEIVE_ROBOT_CMD_DATA.data.custom_flag.custom_flag;
	
	if(ROBOT_CMD_DATA.speed_vector.wz > 2.0f)
	{
		vwz=1;
	}
	else
	{
		vwz=0;
	}	
}


/*******************************************************************************/
/* Public Function                                                             */
/*******************************************************************************/

/**
 * @brief 修改调试数据包
 * @param index 索引
 * @param data  发送数据
 * @param name  数据名称
 */
void ModifyDebugDataPackage(uint8_t index, float data, const char * name)
{
    SEND_DATA_DEBUG.packages[index].data = data;

    if (SEND_DATA_DEBUG.packages[index].name[0] != '\0') {
        return;
    }

    uint8_t i = 0;
    while (name[i] != '\0' && i < 10) {
        SEND_DATA_DEBUG.packages[index].name[i] = name[i];
        i++;
    }

    //TODO:添加对数据名称的一些检查工作
}

/**
 * @brief 获取上位机控制指令：云台姿态，基于欧拉角 r×p×y
 * @param axis 轴id，可配合定义好的轴id宏 AX_PITCH,AX_YAW 使用
 * @return (rad) 云台姿态
 */
inline float GetScCmdGimbalAngle(uint8_t axis)
{
    if (axis == AX_YAW) {
        return ROBOT_CMD_DATA.gimbal.yaw;
    } else if (axis == AX_PITCH) {
        return ROBOT_CMD_DATA.gimbal.pitch;
    }
    return 0.0f;
}

/**
 * @brief 获取上位机控制指令：底盘坐标系下axis方向运动线速度
 * @param axis 轴id，可配合定义好的轴id宏使用
 * @return float (m/s) 底盘坐标系下axis方向运动线速度
 */
inline float GetScCmdChassisSpeed(uint8_t axis)
{
    if (axis == AX_X)
    {
        return ROBOT_CMD_DATA.speed_vector.vx;
    } 
    else if (axis == AX_Y) 
    {
        return ROBOT_CMD_DATA.speed_vector.vy;
    }
    else if (axis == AX_Z)
    {
        return 0;
    }
    return 0.0f;
}

/**
 * @brief 获取上位机控制指令：底盘坐标系下axis方向运动角速度
 * @param axis 轴id，可配合定义好的轴id宏使用
 * @return float (rad/s) 底盘坐标系下axis方向运动角速度
 */
inline float GetScCmdChassisVelocity(uint8_t axis)
{
    if (axis == AX_Z)
    {
        return ROBOT_CMD_DATA.speed_vector.wz;
    } 
    return 0.0f;
}


/**
 * @brief 获取上位机控制指令：底盘离地高度，平衡底盘中可用作腿长参数
 * @param void
 * @return (m) 底盘离地高度
 */
inline float GetScCmdChassisHeight(void)
{
    return ROBOT_CMD_DATA.chassis.leg_length;
}

/**
 * @brief 获取上位机控制指令：开火
 * @param void
 * @return bool 是否开火
 */
inline bool GetScCmdFire(void)
{
    return ROBOT_CMD_DATA.shoot.fire;
}


/**
 * @brief 获取上位机控制指令：启动摩擦轮
 * @param void
 * @return bool 是否启动摩擦轮
 */
inline bool GetScCmdFricOn(void)
{
    return ROBOT_CMD_DATA.shoot.fric_on;
}


ReceivedPacketTwist_s *get_navigation_data_point()
{
  return &Navigation_speed_set;
}
/*------------------------------ End of File ------------------------------*/
