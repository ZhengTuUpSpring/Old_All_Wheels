/**
  ****************************(C) COPYRIGHT 2025 征途****************************
  * @file       Remote.c/h
  * @brief      这里是英雄机器人的遥控器数据接收文件
  *             This is the remote control data receiving file for the hero robot
  * @note
  * @history
  *  Version    Date               Author      			    Modification
  *  V1.1.0     May-13-2025      LinRuiYuan  	 			  	遥控器数据解析
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2025 征途****************************
  */

#include "Remote.h"

#define Remote_Max_Value 660
#define Remote_Middle_Value 0
#define Remote_Min_Value -660

extern DMA_HandleTypeDef hdma_usart1_rx;
extern DMA_HandleTypeDef hdma_usart6_rx;

Remote_Channel RC; /*遥控器结构体变量*/
volatile uint32_t Remote_LastTick = 0U;

uint8_t Remote_Data[36]; /*接收遥控器数据数组*/
uint8_t uart1_buffer[50];
uint8_t uart6_buffer[50];

/*遥控器初始化*/
void Remote_Init(Remote_Channel *rc)
{
    /*初始化摇杆为中值*/
    rc->ch0 = Remote_Middle_Value;
    rc->ch1 = Remote_Middle_Value;
    rc->ch2 = Remote_Middle_Value;
    rc->ch3 = Remote_Middle_Value;
    rc->ch4 = Remote_Middle_Value;

    HAL_UARTEx_ReceiveToIdle_DMA(&huart3, Remote_Data, 36); /*开启DMA空闲中断*/
    __HAL_DMA_DISABLE_IT(&hdma_usart3_rx, DMA_IT_HT);       /*禁止DMA传输过半中断*/
    //		 HAL_UARTEx_ReceiveToIdle_DMA(&huart1,uart1_buffer,sizeof(uart1_buffer));
    //	__HAL_DMA_DISABLE_IT(&hdma_usart1_rx,DMA_IT_HT);
    //		 HAL_UARTEx_ReceiveToIdle_DMA(&huart6,uart6_buffer,sizeof(uart6_buffer));
    //	__HAL_DMA_DISABLE_IT(&hdma_usart6_rx,DMA_IT_HT);
}

/*遥控器数据解析*/
void Remote_Data_Resolving(Remote_Channel *rc, const uint8_t *Remote_Data)
{
    /*摇杆数据解析*/
    rc->ch0 = (((int16_t)(Remote_Data[0] | Remote_Data[1] << 8)) & 0x07FF) - 1024;
    rc->ch1 = (((int16_t)(Remote_Data[1] >> 3 | Remote_Data[2] << 5)) & 0x07FF) - 1024;
    rc->ch2 = (((int16_t)(Remote_Data[2] >> 6 | Remote_Data[3] << 2) | Remote_Data[4] << 10) & 0x07FF) - 1024;
    rc->ch3 = (((int16_t)(Remote_Data[4] >> 1 | Remote_Data[5] << 7)) & 0x07FF) - 1024;
    rc->ch4 = (((int16_t)(Remote_Data[16]) | (Remote_Data[17] << 8)) & 0x07ff) - 1024;
    rc->ch4 = -rc->ch4;
    /*拨盘数据解析*/
    rc->s1 = (Remote_Data[5] >> 4 & 0x000C) >> 2;
    rc->s2 = (Remote_Data[5] >> 4 & 0x0003);
    /**遥控器数据
     *通道0(右侧拨杆左右杆量):-660 - 660        向右为正，向左为负
     *通道1(右侧拨杆前后杆量):-660 - 660        向上为正，向下为负
     *通道2(左侧拨杆左右杆量):-660 - 660         向右为正，向左为负
     *通道3(左侧拨杆前后杆量):-660 - 660					向上为正，向下为负
     *通道4(左上角滚轮量)    :-660 - 660					左拨为正，右拨为负
     *三位开关s1(右侧拨杆)   :  1  -  3          GPS(上):1   ATTI(中):3   ATTI(下):2
     *三位开关s2(左侧拨杆)   :  1  -  3          OFF(上):1   CL(中):3     HL(下):2
     */
}

/*遥控器在线判断：超过 100ms 没有新数据认为离线*/
bool Remote_IsOnline(void)
{
    return (Remote_LastTick != 0U) &&
           ((HAL_GetTick() - Remote_LastTick) <= 100U);
}

///*遥控器数据中断回调函数*/
// void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
//{
//	if(huart->Instance == USART3)
//	{

//		Remote_Data_Resolving(&RC,Remote_Data);
//		/*重新开启DMA空闲中断*/
//
//		HAL_UARTEx_ReceiveToIdle_DMA(&huart3,Remote_Data,36);
//	__HAL_DMA_DISABLE_IT(&hdma_usart3_rx,DMA_IT_HT);
//	}
//	/*从串口助手发送信息给CAN转485模块，用于检查模块连接是否正常*/
////	if(huart->Instance == USART1)
////	{
////		HAL_UART_Transmit_DMA(&huart6,uart1_buffer,sizeof(uart1_buffer));
////		HAL_UARTEx_ReceiveToIdle_DMA(&huart1,uart1_buffer,sizeof(uart1_buffer));
////		__HAL_DMA_DISABLE_IT(&hdma_usart1_rx,DMA_IT_HT);
////	}
////	if(huart->Instance == USART6)
////	{
////		HAL_UART_Transmit_DMA(&huart1,uart6_buffer,sizeof(uart6_buffer));
////		HAL_UARTEx_ReceiveToIdle_DMA(&huart6,uart6_buffer,sizeof(uart6_buffer));
////		__HAL_DMA_DISABLE_IT(&hdma_usart6_rx,DMA_IT_HT);
////	}
//}
