/*
 * INST.h
 * 串行舵机协议指令定义
 * 日期: 2021.12.8
 * 作者: 
 */

#ifndef _INST_H
#define _INST_H

#include <cstdint>

typedef	int8_t s8;
typedef	uint8_t u8;
typedef	uint16_t u16;
typedef	int16_t s16;
typedef	uint32_t u32;
typedef	int32_t s32;

#define INST_PING 0x01
#define INST_READ 0x02
#define INST_WRITE 0x03
#define INST_REG_WRITE 0x04
#define INST_REG_ACTION 0x05
#define INST_SYNC_READ 0x82
#define INST_SYNC_WRITE 0x83

#endif
