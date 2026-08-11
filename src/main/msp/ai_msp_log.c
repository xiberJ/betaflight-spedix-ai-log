/*
 * AI board MSP UART log — SPI flash backed (no PC required during flight)
 */

#include "platform.h"

#ifdef USE_AI_MSP_LOG

#include "string.h"

#include "common/utils.h"

#include "config/feature.h"
#include "fc/runtime_config.h"
#include "fc/rc_modes.h"

#include "msp/ai_msp_log.h"
#include "msp/msp_protocol.h"

#ifdef USE_FLASHFS
#include "io/flashfs.h"
#endif

#ifdef USE_BLACKBOX
#include "blackbox/blackbox.h"
#include "pg/blackbox.h"
#endif

#define AI_MSP_FLASH_HEADER_SIZE      ((uint32_t)sizeof(aiMspFlashHeader_t))
#define AI_MSP_FLASH_ENTRY_SIZE       ((uint32_t)sizeof(aiMspFlashEntry_t))

static uint32_t dropped;
static uint32_t count101;
static uint32_t count105;
static uint32_t count200;
static uint32_t count200Logged;
static bool onlyWhenOverride = true;

#ifdef USE_FLASHFS
static bool flashLoggingActive;
static uint32_t flashEntryCount;
static bool flashErasePending;
static bool wasArmed;
#endif

static uint8_t buildMspV1CommandHex(uint8_t *out, uint8_t outMax, uint8_t size, uint16_t cmd, const uint8_t *payload, uint8_t payloadLen)
{
    if (outMax < 6) {
        return 0;
    }

    uint8_t idx = 0;
    out[idx++] = '$';
    out[idx++] = 'M';
    out[idx++] = '<';
    out[idx++] = size;
    out[idx++] = cmd & 0xFF;

    uint8_t checksum = size ^ (cmd & 0xFF);
    for (uint8_t i = 0; i < payloadLen && idx < outMax - 1; i++) {
        out[idx++] = payload[i];
        checksum ^= payload[i];
    }
    out[idx++] = checksum;

    return idx;
}

#ifdef USE_FLASHFS

static bool aiMspFlashAllowed(void)
{
    if (!flashfsIsSupported()) {
        return false;
    }

#ifdef USE_BLACKBOX
    if (blackboxConfig()->device == BLACKBOX_DEVICE_FLASH) {
        return false;
    }
#endif

    return true;
}

static bool writeFlashHeader(void)
{
    aiMspFlashHeader_t header = {
        .magic = AI_MSP_FLASH_HEADER_MAGIC,
        .version = AI_MSP_FLASH_HEADER_VERSION,
        .entrySize = AI_MSP_FLASH_ENTRY_SIZE,
        .reserved = 0,
    };

    flashfsSeekAbs(0);
    flashfsWrite((const uint8_t *)&header, sizeof(header), true);
    flashfsFlushSync();
    return true;
}

static void detectExistingFlashLog(void)
{
    flashLoggingActive = false;
    flashEntryCount = 0;

    if (!aiMspFlashAllowed()) {
        return;
    }

    aiMspFlashHeader_t header;
    if (flashfsReadAbs(0, (uint8_t *)&header, sizeof(header)) != (int)sizeof(header)) {
        return;
    }

    if (header.magic != AI_MSP_FLASH_HEADER_MAGIC || header.entrySize != AI_MSP_FLASH_ENTRY_SIZE) {
        return;
    }

    const uint32_t used = flashfsGetOffset();
    if (used <= AI_MSP_FLASH_HEADER_SIZE) {
        flashLoggingActive = true;
        return;
    }

    flashEntryCount = (used - AI_MSP_FLASH_HEADER_SIZE) / AI_MSP_FLASH_ENTRY_SIZE;
    flashLoggingActive = true;
}

static bool appendFlashEntry(const aiMspLogEntry_t *entry)
{
    if (!flashLoggingActive || !aiMspFlashAllowed()) {
        return false;
    }

    if (flashfsIsEOF()) {
        return false;
    }

    aiMspFlashEntry_t flashEntry = {
        .timeMs = entry->timeMs,
        .cmd = entry->cmd,
        .flags = entry->flags,
        .channelCount = entry->channelCount,
    };

    for (uint8_t i = 0; i < AI_MSP_LOG_MAX_CHANNELS; i++) {
        flashEntry.channels[i] = entry->channels[i];
    }

    flashfsWrite((const uint8_t *)&flashEntry, sizeof(flashEntry), false);
    flashEntryCount++;
    return true;
}

static bool readFlashEntry(uint32_t index, aiMspLogEntry_t *entry)
{
    if (!entry || index >= flashEntryCount) {
        return false;
    }

    aiMspFlashEntry_t flashEntry;
    const uint32_t offset = AI_MSP_FLASH_HEADER_SIZE + index * AI_MSP_FLASH_ENTRY_SIZE;

    if (flashfsReadAbs(offset, (uint8_t *)&flashEntry, sizeof(flashEntry)) != (int)sizeof(flashEntry)) {
        return false;
    }

    memset(entry, 0, sizeof(*entry));
    entry->timeMs = flashEntry.timeMs;
    entry->cmd = flashEntry.cmd;
    entry->flags = flashEntry.flags;
    entry->channelCount = flashEntry.channelCount;

    for (uint8_t i = 0; i < AI_MSP_LOG_MAX_CHANNELS; i++) {
        entry->channels[i] = flashEntry.channels[i];
    }

    entry->hexLen = buildMspV1CommandHex(
        entry->hex,
        AI_MSP_LOG_MAX_HEX,
        entry->channelCount * sizeof(uint16_t),
        entry->cmd,
        (const uint8_t *)entry->channels,
        entry->channelCount * sizeof(uint16_t)
    );

    return true;
}

static void beginFlashErase(void)
{
    flashfsEraseCompletely();
    flashErasePending = true;
    flashLoggingActive = false;
    flashEntryCount = 0;
}

static void finishFlashEraseIfReady(void)
{
    if (!flashErasePending) {
        return;
    }

    if (flashfsIsEraseInProgress() || !flashfsIsReady()) {
        return;
    }

    writeFlashHeader();
    flashLoggingActive = true;
    flashErasePending = false;
}

#endif // USE_FLASHFS

static void pushEntry(const aiMspLogEntry_t *entry)
{
#ifdef USE_FLASHFS
    if (!appendFlashEntry(entry)) {
        if (flashLoggingActive) {
            dropped++;
        }
    }
#else
    UNUSED(entry);
    dropped++;
#endif
}

void aiMspLogInit(void)
{
    dropped = 0;
    count101 = 0;
    count105 = 0;
    count200 = 0;
    count200Logged = 0;

#ifdef USE_FLASHFS
    flashErasePending = false;
    wasArmed = ARMING_FLAG(ARMED);
    detectExistingFlashLog();
#endif
}

void aiMspLogPoll(void)
{
#ifdef USE_FLASHFS
    finishFlashEraseIfReady();

    const bool armed = ARMING_FLAG(ARMED);
    if (armed && !wasArmed && aiMspFlashAllowed() && !flashErasePending) {
        beginFlashErase();
    }
    wasArmed = armed;

    if (flashLoggingActive) {
        flashfsFlushAsync(false);
    }
#endif
}

void aiMspLogClear(void)
{
    dropped = 0;
    count200Logged = 0;
    count101 = 0;
    count105 = 0;
    count200 = 0;

#ifdef USE_FLASHFS
    if (aiMspFlashAllowed()) {
        beginFlashErase();
    }
#endif
}

void aiMspLogSetOnlyWhenOverride(bool enabled)
{
    onlyWhenOverride = enabled;
}

bool aiMspLogGetOnlyWhenOverride(void)
{
    return onlyWhenOverride;
}

bool aiMspLogGetStats(aiMspLogStats_t *stats)
{
    if (!stats) {
        return false;
    }

    memset(stats, 0, sizeof(*stats));
    stats->magic = AI_MSP_LOG_MAGIC;
    stats->dropped = dropped;
    stats->count101 = count101;
    stats->count105 = count105;
    stats->count200 = count200;
    stats->count200Logged = count200Logged;
    stats->onlyWhenOverride = onlyWhenOverride ? 1 : 0;
    stats->logPort = AI_MSP_LOG_UART;

#ifdef USE_FLASHFS
    stats->storage = AI_MSP_LOG_STORAGE_FLASH;
    stats->flashEntries = flashEntryCount;
    stats->flashUsedBytes = AI_MSP_FLASH_HEADER_SIZE + flashEntryCount * AI_MSP_FLASH_ENTRY_SIZE;
    stats->flashTotalBytes = flashfsIsSupported() ? flashfsGetSize() : 0;

    if (flashfsIsSupported() && AI_MSP_FLASH_ENTRY_SIZE > 0) {
        const uint32_t dataBytes = stats->flashTotalBytes > AI_MSP_FLASH_HEADER_SIZE
            ? stats->flashTotalBytes - AI_MSP_FLASH_HEADER_SIZE
            : 0;
        stats->capacity = dataBytes / AI_MSP_FLASH_ENTRY_SIZE;
    }

    stats->count = flashEntryCount > 0xFFFF ? 0xFFFF : (uint16_t)flashEntryCount;
#else
    stats->storage = AI_MSP_LOG_STORAGE_RAM;
#endif

    return true;
}

uint16_t aiMspLogReadEntries(aiMspLogEntry_t *dest, uint16_t maxEntries, uint32_t startIndex)
{
    if (!dest || maxEntries == 0) {
        return 0;
    }

#ifdef USE_FLASHFS
    uint16_t read = 0;

    for (uint16_t i = 0; i < maxEntries; i++) {
        const uint32_t index = startIndex + i;
        if (index >= flashEntryCount) {
            break;
        }
        if (!readFlashEntry(index, &dest[read])) {
            break;
        }
        read++;
    }

    return read;
#else
    UNUSED(startIndex);
    return 0;
#endif
}

void aiMspLogOnMspCommand(const mspPort_t *msp)
{
    if (!msp || !msp->port) {
        return;
    }

    if (msp->port->identifier != AI_MSP_LOG_UART) {
        return;
    }

    if (msp->packetType != MSP_PACKET_COMMAND) {
        return;
    }

    const uint16_t cmd = msp->cmdMSP;

    switch (cmd) {
    case MSP_STATUS:
        count101++;
        return;
    case MSP_RC:
        count105++;
        return;
    case MSP_SET_RAW_RC:
        count200++;
        break;
    default:
        return;
    }

    if (onlyWhenOverride && !IS_RC_MODE_ACTIVE(BOXMSPOVERRIDE)) {
        return;
    }

#ifdef USE_FLASHFS
    if (!flashLoggingActive || flashErasePending) {
        return;
    }
#endif

    aiMspLogEntry_t entry;
    memset(&entry, 0, sizeof(entry));

    entry.timeMs = millis();
    entry.cmd = cmd;
    entry.flags = (IS_RC_MODE_ACTIVE(BOXMSPOVERRIDE) ? 0x01 : 0) | (ARMING_FLAG(ARMED) ? 0x02 : 0);

    const uint8_t payloadLen = msp->dataSize;
    const uint8_t chCount = MIN(payloadLen / sizeof(uint16_t), AI_MSP_LOG_MAX_CHANNELS);
    entry.channelCount = chCount;

    for (uint8_t i = 0; i < chCount; i++) {
        const uint8_t off = i * sizeof(uint16_t);
        entry.channels[i] = (uint16_t)msp->inBuf[off] | ((uint16_t)msp->inBuf[off + 1] << 8);
    }

    entry.hexLen = buildMspV1CommandHex(entry.hex, AI_MSP_LOG_MAX_HEX, payloadLen, cmd, msp->inBuf, payloadLen);

    pushEntry(&entry);
    count200Logged++;
}

bool aiMspLogMspOutCommand(int16_t cmdMSP, sbuf_t *src, sbuf_t *dst)
{
    switch (cmdMSP) {
    case MSP2_AI_MSP_LOG_STATS: {
        aiMspLogStats_t stats;
        aiMspLogGetStats(&stats);
        sbufWriteU32(dst, stats.magic);
        sbufWriteU16(dst, stats.count);
        sbufWriteU16(dst, stats.capacity);
        sbufWriteU32(dst, stats.dropped);
        sbufWriteU32(dst, stats.count101);
        sbufWriteU32(dst, stats.count105);
        sbufWriteU32(dst, stats.count200);
        sbufWriteU32(dst, stats.count200Logged);
        sbufWriteU8(dst, stats.onlyWhenOverride);
        sbufWriteU8(dst, stats.logPort);
        sbufWriteU8(dst, stats.storage);
        sbufWriteU8(dst, stats.reserved);
        sbufWriteU32(dst, stats.flashEntries);
        sbufWriteU32(dst, stats.flashUsedBytes);
        sbufWriteU32(dst, stats.flashTotalBytes);
        return true;
    }

    case MSP2_AI_MSP_LOG_READ: {
        uint8_t maxEntries = 8;
        uint32_t startIndex = 0;

        if (sbufBytesRemaining(src)) {
            maxEntries = sbufReadU8(src);
            if (maxEntries == 0) {
                maxEntries = 8;
            }
            if (maxEntries > 8) {
                maxEntries = 8;
            }
        }
        if (sbufBytesRemaining(src) >= 4) {
            startIndex = sbufReadU32(src);
        }

        aiMspLogEntry_t batch[8];
        const uint16_t n = aiMspLogReadEntries(batch, maxEntries, startIndex);

        sbufWriteU16(dst, n);
        for (uint16_t i = 0; i < n; i++) {
            const aiMspLogEntry_t *e = &batch[i];
            sbufWriteU32(dst, e->timeMs);
            sbufWriteU16(dst, e->cmd);
            sbufWriteU8(dst, e->flags);
            sbufWriteU8(dst, e->channelCount);
            for (uint8_t c = 0; c < AI_MSP_LOG_MAX_CHANNELS; c++) {
                sbufWriteU16(dst, e->channels[c]);
            }
            sbufWriteU8(dst, e->hexLen);
            sbufWriteData(dst, e->hex, e->hexLen);
        }
        return true;
    }

    default:
        return false;
    }
}

bool aiMspLogMspInCommand(int16_t cmdMSP, sbuf_t *src)
{
    UNUSED(src);

    switch (cmdMSP) {
    case MSP2_AI_MSP_LOG_CLEAR:
        aiMspLogClear();
        return true;
    default:
        return false;
    }
}

#endif // USE_AI_MSP_LOG
