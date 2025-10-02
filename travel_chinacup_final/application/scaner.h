#ifndef __SCANER_H
#define __SCANER_H
#include "sys.h"
#include "pid.h"
#define Lamp_Max 16   //循迹灯最大数
typedef struct scaner	
{
	uint32_t detail;  //二进制灯数据
	float error;			//误差
	u8 ledNum;				//灯的数量
	u8 lineNum;      //linenum用来记录有多少条引导线
}SCANER;

#define LFB_SENSOR_NUM 16   //循迹板传感器数量
struct Scaner_Set {
	float CatchsensorNum;   //目标位置
	int8_t EdgeIgnore;			//忽略灯
};

extern volatile struct Scaner_Set scaner_set;

extern volatile SCANER Scaner;
extern const float line_weight[16];
void Go_Line(float speed);
void get_detail(void);
uint8_t Line_Scan(SCANER *scaner, unsigned char sensorNum, int8_t edge_ignore);
void actions(uint8_t action);
uint8_t getline_error(void);


#define GPIO_Left1 GPIOE
#define GPIO_Left1_P GPIO_PIN_6
#define GPIO_Left2 GPIOE
#define GPIO_Left2_P GPIO_PIN_5
#define GPIO_Left3 GPIOE
#define GPIO_Left3_P GPIO_PIN_4
#define GPIO_Left4 GPIOE
#define GPIO_Left4_P GPIO_PIN_3
#define GPIO_Left5 GPIOA
#define GPIO_Left5_P GPIO_PIN_5
#define GPIO_Left6 GPIOB
#define GPIO_Left6_P GPIO_PIN_7
#define GPIO_Left7 GPIOB
#define GPIO_Left7_P GPIO_PIN_6
#define GPIO_Left8 GPIOB
#define GPIO_Left8_P GPIO_PIN_5


#define GPIO_Right1 GPIOD
#define GPIO_Right1_P GPIO_PIN_0
#define GPIO_Right2 GPIOD
#define GPIO_Right2_P GPIO_PIN_1
#define GPIO_Right3 GPIOD
#define GPIO_Right3_P GPIO_PIN_2
#define GPIO_Right4 GPIOD
#define GPIO_Right4_P GPIO_PIN_3
#define GPIO_Right5 GPIOD
#define GPIO_Right5_P GPIO_PIN_4
#define GPIO_Right6 GPIOD
#define GPIO_Right6_P GPIO_PIN_7
#define GPIO_Right7 GPIOB
#define GPIO_Right7_P GPIO_PIN_3
#define GPIO_Right8 GPIOB
#define GPIO_Right8_P GPIO_PIN_4
#endif
