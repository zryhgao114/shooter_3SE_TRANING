#ifndef _MOTOR_INIT_H_
#define _MOTOR_INIT_H_

#include <stdint.h>

/* pid_type 在本文件的 motor_t 中作为成员类型使用，必须在此可见 */
#include "PID.h"
#include "can.h"

typedef enum 
{
    //DJI电机
    MOTOR_2006,
	MOTOR_3508,
	MOTOR_6020,
	//DM电机
	MOTOR_DM4310,
	MOTOR_DM6006,
	MOTOR_DM4340,
	MOTOR_DM6248,
	MOTOR_DM8009,
	MOTOR_DM10010,
	//LK电机
	MOTOR_MG8016,
	MOTOR_MG4005I10,
	MOTOR_MG6012

} motor_type;

typedef enum 
{
    FORWARD = 1,    //前进
    REVERSE = -1,   //后退
} motor_direction;

typedef struct
{
	uint32_t    FrameCounter;            //报帧->判断通信 
	int16_t    	RealSpeed;         	     //实际转速
	int16_t    	Current;                 //电流值
	int16_t		Voltage;                 //电压值
	uint16_t    Mechanical_Angle[2];     //角度
	int16_t     Temperature;             //温度
	uint16_t    Encoder;				 //编译码

} motor_data;

typedef enum
{
    MODE_CURRENT = 0,   //电流环
    MODE_TORQUE,        //力矩
    MODE_SPEED,         //速度
    MODE_ANGLE,         //位置
    MODE_MIT,           //达妙 MIT 协议
    MODE_POS_VEL        //达妙位置速度协议（float P_des + float V_des）
} motor_control_mode;

typedef struct 
{
	//电机的基本信息
	motor_type 			type;
	uint32_t 			id;
	uint8_t        		error_id;    		//故障码
	uint32_t			CAN_id;				//CAN 标识符（0x200 / 0x141 等放不进 uint8_t）
	uint8_t         	Reductionratio;		//减速比
	motor_direction 	dir;				//转动方向
	motor_control_mode  mode;               //电机模式
	//反馈信息
	motor_data      	feedback;

	int16_t         	initcirnum;    		//开始圈数
	int16_t         	realcirnum;			//真实圈数
	
	float           	initangle;			//开始角度
	float           	realangle;			//真实角度

	float           	realrotationrate;   //真实转速
	//目标信息
	int16_t         	targetcirnum;		//目标圈数

	float           	targetangle;		//目标角度

	float           	targetrotationrate; //目标转速
	//PID
	pid_type*       	positionPID;		//位置环
	pid_type*       	speedPID;           //速度环

	float               out;
	//CAN通信
	CAN_TxFrame_t       can_txframe;
	//保护机制
	uint8_t             protect;            //电机故障时为1
} motor_t;

extern motor_t DJI3508[3];
extern motor_t DM6006;
extern motor_t DM4310;
extern motor_t DM4310_Pitch;

void MotorInit(void);
/*
 * 把电机结构体里的运行期数据清零（反馈、角度、目标、输出、保护位、PID 状态），
 * 保留 type/id/CAN_id/dir/mode/减速比/PID 指针等配置。
 * 反馈 FrameCounter==0（上电未收到帧 / 掉线后重新上电）时调用，避免沿用
 * 电机断电前的旧角度/旧目标。
 */
void Motor_ResetRuntime(motor_t *mot);

#endif
