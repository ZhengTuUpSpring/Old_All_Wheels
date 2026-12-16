#ifndef CANHANDLER_H
#define CANHANDLER_H

#include "arm_math.h"
#include "CanFilterInit.h"
#include "BspCan.h"

#define LaunchTxId      0x200
#define Trigger1Id      0x201
#define Trigger2Id      0x202
#define DriverId        0x203

#define PitchTxId       0x1FF
#define PitchRxId       0x206

#define AutoLaunchRxId  0x520

#define VTMHeadId       0x400
#define VTMTailId       0x401
#define VTMResetId      0x402

/* 双板 DR16 透传 CAN2 标准帧 ID (方向隔离，杜绝回环) */
#define DR16DownToUpId  0x410   /* 下板 USART3 -> 上板 CAN2 接收 */
#define DR16UpToDownId  0x411   /* 上板 USART3 -> 下板 CAN2 发送 */

#define DM_MotorId          0x005
#define DM_MotorPosVelId    0x100 + DM_MotorId
#define DM_MotorVelId       0x200 + DM_MotorId
#define DM_MotorForPosId    0x300 + DM_MotorId
#define DM_MotorParaId      0x7FF
#define DM_MotorFBId        0x100   /* MST_ID = 0x100+id(0x105) 或 0x100 */
#define DM_MotorFBId_Def    0x10    /* 出厂默认 MST_ID = 0x10+id(0x15) */
#define DM_MotorFBId_Mst    0x05    /* 上位机 Master ID = 0x05 时反馈帧 ID 直接为 0x05 */

#define FireLimitId     0x250

void CAN_Init(void);

CAN_TxState_t SendLaunchInstruction(uint8_t *txbuf);
CAN_TxState_t SendPitchInstruction(uint8_t *txbuf);

CAN_TxState_t SendVTMHeadInstruction(uint8_t *txbuf);
CAN_TxState_t SendVTMTailInstruction(uint8_t *txbuf);
CAN_TxState_t SendVTMResetInstruction(uint8_t *txbuf);
CAN_TxState_t SendDR16UpToDownInstruction(uint8_t *txbuf);

CAN_TxState_t SendAutoLaunchInstruction(uint8_t *txbuf);

/* 达妙电机 */
CAN_TxState_t SendDM_MotorInstruction(const uint8_t *txbuf);
CAN_TxState_t SendDM_MotorPosVelInstruction(const uint8_t *txbuf);
CAN_TxState_t SendDM_MotorVelTxInstruction(const uint8_t *txbuf);
CAN_TxState_t SendDM_MotorForPosInstruction(const uint8_t *txbuf);
CAN_TxState_t SendDM_MotorParaInstruction(const uint8_t *txbuf);

#endif