/*
 * AI board MSP UART log (LE071 / Viztra integration)
 * Records MSP_SET_RAW_RC from UART3 to onboard SPI flash (no PC during flight).
 */

#pragma once

#include "platform.h"

#include "io/serial.h"

#include "msp/msp_serial.h"

#define USE_AI_MSP_LOG

#ifdef USE_AI_MSP_LOG

#ifndef AI_MSP_LOG_UART
#define AI_MSP_LOG_UART  SERIAL_PORT_UART3
#endif

#define AI_MSP_LOG_MAX_HEX            32
#define AI_MSP_LOG_MAX_CHANNELS       8

#define MSP2_AI_MSP_LOG_STATS         0x3100
#define MSP2_AI_MSP_LOG_READ          0x3101
#define MSP2_AI_MSP_LOG_CLEAR         0x3102

#define AI_MSP_LOG_MAGIC              0x41494D53  // 'AIMS'
#define AI_MSP_FLASH_HEADER_MAGIC     0x41494D4C  // 'AIML'
#define AI_MSP_FLASH_HEADER_VERSION   1

#define AI_MSP_LOG_STORAGE_RAM        0
#define AI_MSP_LOG_STORAGE_FLASH      1

typedef struct aiMspLogEntry_s {
    uint32_t timeMs;
    uint16_t cmd;
    uint8_t flags;          // bit0 mspOverride, bit1 armed
    uint8_t channelCount;
    uint16_t channels[AI_MSP_LOG_MAX_CHANNELS];
    uint8_t hexLen;
    uint8_t hex[AI_MSP_LOG_MAX_HEX];
} aiMspLogEntry_t;

typedef struct __attribute__((packed)) aiMspFlashEntry_s {
    uint32_t timeMs;
    uint16_t cmd;
    uint8_t flags;
    uint8_t channelCount;
    uint16_t channels[AI_MSP_LOG_MAX_CHANNELS];
} aiMspFlashEntry_t;

typedef struct __attribute__((packed)) aiMspFlashHeader_s {
    uint32_t magic;
    uint16_t version;
    uint16_t entrySize;
    uint32_t reserved;
} aiMspFlashHeader_t;

typedef struct aiMspLogStats_s {
    uint32_t magic;
    uint16_t count;
    uint16_t capacity;
    uint32_t dropped;
    uint32_t count101;
    uint32_t count105;
    uint32_t count200;
    uint32_t count200Logged;
    uint8_t onlyWhenOverride;
    uint8_t logPort;
    uint8_t storage;        // AI_MSP_LOG_STORAGE_*
    uint8_t reserved;
    uint32_t flashEntries;
    uint32_t flashUsedBytes;
    uint32_t flashTotalBytes;
} aiMspLogStats_t;

void aiMspLogInit(void);
void aiMspLogPoll(void);
void aiMspLogOnMspCommand(const mspPort_t *msp);
void aiMspLogClear(void);
bool aiMspLogGetStats(aiMspLogStats_t *stats);
uint16_t aiMspLogReadEntries(aiMspLogEntry_t *dest, uint16_t maxEntries, uint32_t startIndex);
void aiMspLogSetOnlyWhenOverride(bool enabled);
bool aiMspLogGetOnlyWhenOverride(void);

bool aiMspLogMspOutCommand(int16_t cmdMSP, sbuf_t *src, sbuf_t *dst);
bool aiMspLogMspInCommand(int16_t cmdMSP, sbuf_t *src);

#else

static inline void aiMspLogOnMspCommand(const mspPort_t *msp) { UNUSED(msp); }
static inline void aiMspLogPoll(void) {}

#endif
