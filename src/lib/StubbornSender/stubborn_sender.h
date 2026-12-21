#pragma once

#include <cstdint>

// The number of times to resend the same package index before going to RESYNC
#define SSENDER_MAX_MISSED_PACKETS 20

typedef enum {
    SENDER_IDLE = 0,
    SEND_PENDING,
    SENDING,
    WAIT_UNTIL_NEXT_CONFIRM,
    RESYNC,
    RESYNC_THEN_SEND, // perform a RESYNC then go to SENDING
} stubborn_sender_state_e;

class StubbornSender
{
public:
    StubbornSender();
    void setMaxPackageIndex(uint8_t maxPackageIndex);
    void ResetState();
    void UpdateTelemetryRate(uint16_t airRate, uint8_t tlmRatio, uint8_t tlmBurst);
    void SetDataToTransmit(uint8_t* dataToTransmit, uint8_t lengthToTransmit);
    /**
     * @brief  复制当前 MSP 分片，并返回对应的确认编号或结束编号。
     * @param  outData  接收复制字节的调用方缓冲区。
     * @param  maxLen  缓冲区可容纳的最大字节数。
     * @return  数据分片使用的非零编号、0 结束标记或重同步编号。
     */
    uint8_t GetCurrentPayload(uint8_t *outData, uint8_t maxLen);
    /**
     * @brief  根据接收端回送的确认位推进 MSP 传输状态。
     * @param  telemetryConfirmValue  OTA 链路统计帧中的接收确认位。
     */
    void ConfirmCurrentPayload(bool telemetryConfirmValue);
    bool IsActive() const { return senderState != SENDER_IDLE; }
    uint16_t GetMaxPacketsBeforeResync() const { return maxWaitCount; }
private:
    uint8_t *data;
    uint8_t length;
    uint8_t currentOffset;
    uint8_t bytesLastPayload;
    uint8_t currentPackage;
    bool telemetryConfirmExpectedValue;
    uint16_t waitCount;
    uint16_t maxWaitCount;
    uint8_t maxPackageIndex;
    stubborn_sender_state_e senderState;
};
