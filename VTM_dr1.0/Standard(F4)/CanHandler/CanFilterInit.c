/**
  ****************************(C) COPYRIGHT 2025 征途****************************
  * @file       CAN_FilterInit.c/h
  * @brief      这里是CAN过滤器初始化程序
  *
  * @note
  * @history
  *  Version    Date            				Author      Modification
  *  V1.0.0     September-17-2025 	  		  LinRuiYuan
  *
  @verbatim
  @endverbatim
  ****************************(C) COPYRIGHT 2025 征途****************************
  */

#include "CanFilterInit.h"
#include "CanHandler.h"

#define CAN1Handle
#define CAN2Handle
// #define CAN2Handle

#if !defined(CAN1Handle) && !defined(CAN2Handle)

#warning "you should complement CAN1Handle or CAN2Handle"

#endif

CAN_Filter_State_t CAN_Filter_Init(void)
{
    CAN_FilterTypeDef sFilterConfig;
    CAN_Filter_State_t state = 0;
#ifdef CAN1Handle
    if (hcan1.State == HAL_CAN_STATE_READY)
    {
        /*配置CAN1过滤器*/
        sFilterConfig.FilterBank = 0;
        sFilterConfig.FilterMode = CAN_FILTERMODE_IDLIST; /*若无过滤ID需选掩码模式，选择列表模式则无法接收消息*/
        sFilterConfig.FilterScale = CAN_FILTERSCALE_16BIT;

        sFilterConfig.FilterIdHigh = LeftFrontId << 5;
        sFilterConfig.FilterIdLow = RightFrontId << 5;
        sFilterConfig.FilterMaskIdHigh = RightRearId << 5;
        sFilterConfig.FilterMaskIdLow = LeftRearId << 5;

        sFilterConfig.FilterFIFOAssignment = CAN_RX_FIFO0;
        sFilterConfig.FilterActivation = ENABLE;
        sFilterConfig.SlaveStartFilterBank = 14;
        if (HAL_CAN_ConfigFilter(&hcan1, &sFilterConfig) != HAL_OK)
        {
            state = CAN1FilterConfigFilterError;
            return state;
        }

        sFilterConfig.FilterBank = 1;
        sFilterConfig.FilterMode = CAN_FILTERMODE_IDLIST; /*若无过滤ID需选掩码模式，选择列表模式则无法接收消息*/
        sFilterConfig.FilterScale = CAN_FILTERSCALE_16BIT;

        sFilterConfig.FilterIdHigh = GimbalRxId << 5;
        sFilterConfig.FilterIdLow = 0x00;
        sFilterConfig.FilterMaskIdHigh = 0x00;
        sFilterConfig.FilterMaskIdLow = 0x00;

        sFilterConfig.FilterFIFOAssignment = CAN_RX_FIFO0;
        sFilterConfig.FilterActivation = ENABLE;
        sFilterConfig.SlaveStartFilterBank = 14;
        if (HAL_CAN_ConfigFilter(&hcan1, &sFilterConfig) != HAL_OK)
        {
            state = CAN1FilterConfigFilterError;
            return state;
        }

        if (HAL_CAN_Start(&hcan1) != HAL_OK)
        {
            state = CAN1StartError;
            return state;
        }
        if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
        {
            state = CAN1ActivateNotificationError;
            return state;
        }
        state = CAN1Filter_OK;
    }
    else
        state = CAN1InitError;
#endif

#ifdef CAN2Handle
    if (hcan2.State == HAL_CAN_STATE_READY)
    {
        /*配置CAN2过滤器*/
        sFilterConfig.FilterBank = 14;
        sFilterConfig.FilterMode = CAN_FILTERMODE_IDLIST; /*若无过滤ID需选掩码模式，选择列表模式则无法接收消息*/
        sFilterConfig.FilterScale = CAN_FILTERSCALE_16BIT;

        sFilterConfig.FilterIdHigh = SuperCapId << 5;
        sFilterConfig.FilterIdLow = AutoLaunchId << 5;
        sFilterConfig.FilterMaskIdHigh = VTM03HeadId << 5;
        sFilterConfig.FilterMaskIdLow = VTM03TailId << 5;

        sFilterConfig.FilterFIFOAssignment = CAN_RX_FIFO0;
        sFilterConfig.FilterActivation = ENABLE;
        sFilterConfig.SlaveStartFilterBank = 14;
        if (HAL_CAN_ConfigFilter(&hcan2, &sFilterConfig) != HAL_OK)
        {
            state = CAN2FilterConfigFilterError;
            return state;
        }

        /* 扩展 CAN2 过滤器 Bank 15: 接收 VTM03ResetId(0x402) 与上板透传的 DR16UpToDownId(0x411) */
        sFilterConfig.FilterBank = 15;
        sFilterConfig.FilterMode = CAN_FILTERMODE_IDLIST;
        sFilterConfig.FilterScale = CAN_FILTERSCALE_16BIT;

        sFilterConfig.FilterIdHigh = VTM03ResetId << 5;
        sFilterConfig.FilterIdLow = DR16UpToDownId << 5;
        sFilterConfig.FilterMaskIdHigh = 0x0000;
        sFilterConfig.FilterMaskIdLow = 0x0000;

        sFilterConfig.FilterFIFOAssignment = CAN_RX_FIFO0;
        sFilterConfig.FilterActivation = ENABLE;
        sFilterConfig.SlaveStartFilterBank = 14;
        if (HAL_CAN_ConfigFilter(&hcan2, &sFilterConfig) != HAL_OK)
        {
            state = CAN2FilterConfigFilterError;
            return state;
        }
        if (HAL_CAN_Start(&hcan2) != HAL_OK)
        {
            state = CAN2StartError;
            return state;
        }
        if (HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
        {
            state = CAN2ActivateNotificationError;
            return state;
        }
        state += CAN2Filter_OK;
    }
    else
        state += CAN2InitError;
#endif
    return state;
}