#ifndef CANHANDLER_H
#define CANHANDLER_H

#include "arm_math.h"
#include "CanFilterInit.h"
#include "BspCan.h"

#define LaunchTxId  0x200
#define Trigger1Id  0x201
#define Trigger2Id  0x202
#define DriverId    0x203

#define PitchTxId  0x1FF
#define PitchRxId  0x206

#define AutoLaunchRxId  0x520	

#define VTMHeadId  0x400
#define VTMTailId  0x401
#define VTMResetId 0x402

/* 底板 -> 头板：DR16 转发帧 */
#define DR162HeadId 0x410
#define DR162TailId 0x411

#define DM_MotorId			0x005
#define DM_MotorPosVelId	0x100 + DM_MotorId
#define DM_MotorVelId		0x200 + DM_MotorId
#define DM_MotorForPosId	0x300 + DM_MotorId
#define DM_MotorParaId		0x7FF
#define DM_MotorFBId		0x100

#define FireLimitId 0x250

void CAN_Init(void);

CAN_TxState_t SendLaunchInstruction(uint8_t *txbuf);
CAN_TxState_t SendPitchInstruction(uint8_t *txbuf);

CAN_TxState_t SendVTMHeadInstruction(uint8_t *txbuf);
CAN_TxState_t SendVTMTailInstruction(uint8_t *txbuf);
CAN_TxState_t SendVTMResetInstruction(uint8_t *txbuf);

CAN_TxState_t SendAutoLaunchInstruction(uint8_t *txbuf);

/*达妙电机*/
CAN_TxState_t SendDM_MotorInstruction(const uint8_t *txbuf);
CAN_TxState_t SendDM_MotorPosVelInstruction(const uint8_t *txbuf);
CAN_TxState_t SendDM_MotorVelTxInstruction(const uint8_t *txbuf);
CAN_TxState_t SendDM_MotorForPosInstruction(const uint8_t *txbuf);
CAN_TxState_t SendDM_MotorParaInstruction(const uint8_t *txbuf);

#endif