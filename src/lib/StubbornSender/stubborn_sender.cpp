#include <cstdint>
#include <algorithm>
#include <cstring>
#include "stubborn_sender.h"

StubbornSender::StubbornSender()
    : data(nullptr), length(0)
{
    ResetState();
}

void StubbornSender::setMaxPackageIndex(uint8_t maxPackageIndex)
{
    if (this->maxPackageIndex != maxPackageIndex)
    {
        this->maxPackageIndex = maxPackageIndex;
        ResetState();
    }
}

void StubbornSender::ResetState()
{
    bytesLastPayload = 0;
    currentOffset = 0;
    currentPackage = 1;
    telemetryConfirmExpectedValue = true;
    waitCount = 0;
    // 80 corresponds to UpdateTelemetryRate(ANY, 2, 1), which is what the TX uses in boost mode
    maxWaitCount = 80;
    senderState = SENDER_IDLE;
}

/***
 * Queues a message to send, will abort the current message if one is currently being transmitted
 ***/
void StubbornSender::SetDataToTransmit(uint8_t* dataToTransmit, uint8_t lengthToTransmit)
{
    // if (lengthToTransmit / bytesPerCall >= maxPackageIndex)
    // {
    //     return;
    // }

    length = lengthToTransmit;
    data = dataToTransmit;
    currentOffset = 0;
    currentPackage = 1;
    waitCount = 0;
    senderState = (senderState == SENDER_IDLE) ? SEND_PENDING : RESYNC_THEN_SEND;
}

/**
 * @brief  将当前分片复制到 OTA 发包缓冲区。
 * @param  outData  目标缓冲区，由发包方提供。
 * @param  maxLen  目标缓冲区的可写字节数。
 * @return  携带数据的分片编号，或用于结束及重同步的编号。
 */
uint8_t StubbornSender::GetCurrentPayload(uint8_t *outData, uint8_t maxLen)
{
    uint8_t packageIndex;

    bytesLastPayload = 0;
    switch (senderState)
    {
    case RESYNC:
    case RESYNC_THEN_SEND:
        packageIndex = maxPackageIndex;
        break;
    case SEND_PENDING:
        // This package can now be acked
        senderState = SENDING;
        // fallthrough
    case SENDING:
        {
            bytesLastPayload = std::min((uint8_t)(length - currentOffset), maxLen);
            // 2.x 对编号 0 只确认结束，不复制数据，因此每个数据分片都必须有非零编号。
#if defined(ELRS_OTA_V2)
            packageIndex = currentPackage;
#else
            // 3.x 可以将最后一段数据放入编号 0 的结束帧。
            if (currentPackage > 1 && (currentOffset + bytesLastPayload) >= length)
                packageIndex = 0;
            else
                packageIndex = currentPackage;
#endif

            memcpy(outData, &data[currentOffset], bytesLastPayload);
        }
        break;
    default:
        packageIndex = 0;
    }

    return packageIndex;
}

/**
 * @brief  根据接收端确认位推进重发或分片状态。
 * @param  telemetryConfirmValue  接收端在链路统计中回送的交替确认位。
 */
void StubbornSender::ConfirmCurrentPayload(bool telemetryConfirmValue)
{
    stubborn_sender_state_e nextSenderState = senderState;

    switch (senderState)
    {
    case SENDING:
        if (telemetryConfirmValue != telemetryConfirmExpectedValue)
        {
            waitCount++;
            if (waitCount > maxWaitCount)
            {
                telemetryConfirmExpectedValue = !telemetryConfirmValue;
                nextSenderState = RESYNC;
            }
            break;
        }

        currentOffset += bytesLastPayload;
        if (currentOffset >= length)
        {
            // 2.x 每条消息都需要独立的编号 0 结束帧，3.x 仅在最后一段未携带结束标记时补发。
#if defined(ELRS_OTA_V2)
            nextSenderState = WAIT_UNTIL_NEXT_CONFIRM;
#else
            if (currentPackage == 1)
                nextSenderState = WAIT_UNTIL_NEXT_CONFIRM;
            else
                nextSenderState = SENDER_IDLE;
#endif
        }

        currentPackage++;
        telemetryConfirmExpectedValue = !telemetryConfirmExpectedValue;
        waitCount = 0;
        break;

    case RESYNC:
    case RESYNC_THEN_SEND:
    case WAIT_UNTIL_NEXT_CONFIRM:
        if (telemetryConfirmValue == telemetryConfirmExpectedValue)
        {
            nextSenderState = (senderState == RESYNC_THEN_SEND) ? SENDING : SENDER_IDLE;
            telemetryConfirmExpectedValue = !telemetryConfirmValue;
        }
        // switch to resync if tx does not confirm value fast enough
        else if (senderState == WAIT_UNTIL_NEXT_CONFIRM)
        {
            waitCount++;
            if (waitCount > maxWaitCount)
            {
                telemetryConfirmExpectedValue = !telemetryConfirmValue;
                nextSenderState = RESYNC;
            }
        }
        break;

    case SEND_PENDING:
        // TelemetryConfirm acks are not accepted before sending
        // fallthrough
    case SENDER_IDLE:
        break;
    }

    senderState = nextSenderState;
}

/*
 * Called when the telemetry ratio or air rate changes, calculate
 * the new threshold for how many times the telemetryConfirmValue
 * can be wrong in a row before giving up and going to RESYNC
 */
void StubbornSender::UpdateTelemetryRate(uint16_t airRate, uint8_t tlmRatio, uint8_t tlmBurst)
{
    // consipicuously unused airRate parameter, the wait count is strictly based on number
    // of packets, not time between the telemetry packets, or a wall clock timeout
    (void)airRate;
    // The expected number of packet periods between telemetry packets
    uint32_t packsBetween = tlmRatio * (1 + tlmBurst) / tlmBurst;
    maxWaitCount = packsBetween * SSENDER_MAX_MISSED_PACKETS;
}
