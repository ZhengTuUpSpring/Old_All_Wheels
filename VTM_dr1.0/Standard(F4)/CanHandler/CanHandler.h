#ifndef CANHANDLER_H
#define CANHANDLER_H

#include "arm_math.h"
#include "CanFilterInit.h"
#include "BspCan.h"

#define ChassisTxId    0x200

#define LeftFrontId    0x201
#define RightFrontId   0x202
#define RightRearId    0x203
#define LeftRearId     0x204

#define GimbalTxId     0x1FF
#define GimbalRxId     0x205

#define SuperCapId     0x2FF
#define SendSuperCapId 0x300
#define SuperCapInitId 0x301

#define AutoLaunchId   0x520
#define fireInitId     0x250
#define IMUID_TX_Up    0x251

#define VTM03HeadId     0x400
#define VTM03TailId     0x401
#define VTM03ResetId    0x402

/* 双板 DR16 透传 CAN2 标准帧 ID (方向隔离，杜绝回环) */
#define DR16DownToUpId  0x410   /* 下板 USART3 -> 上板 CAN2 发送 */
#define DR16UpToDownId  0x411   /* 上板 USART3 -> 下板 CAN2 接收 */

void CAN_Init(void);
CAN_TxState_t SendChassisInstruction(uint8_t *txbuf);
CAN_TxState_t SendGimbalInstruction(uint8_t *txbuf);
CAN_TxState_t SendSupCapCtrInstruction(uint8_t *txbuf);
CAN_TxState_t SendSupCapInitInstruction(uint8_t *txbuf);
CAN_TxState_t fireInitInstruction(uint8_t *txbuf);
CAN_TxState_t SendIMUInitInstruction(uint8_t *txbuf);
CAN_TxState_t SendDR16DownToUpInstruction(uint8_t *txbuf);

#endif