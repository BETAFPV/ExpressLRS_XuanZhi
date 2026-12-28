#ifndef H_CRSF_CONTROLLER
#define H_CRSF_CONTROLLER

#include "handset.h"
#include "crsf_protocol.h"
#ifndef TARGET_NATIVE
#include "HardwareSerial.h"
#endif
#include "common.h"

#ifdef PLATFORM_ESP32
#include "driver/uart.h"
#endif

#if defined(ELRS_TX_UART_UID)
/**
 * @brief 将 UART 收到的 UID 请求交给 TX 主循环保存。
 * @param uid 指向 6 字节 UID，返回后调用者可复用缓冲区。
 * @note ESP8285 的串口设备轮询与 TX 主循环在同一线程执行。
 */
void queueUartTxUid(const uint8_t *uid);
#endif

class CRSFHandset final : public Handset
{

public:
    /////Variables/////
    void Begin() override;
    void End() override;

#ifdef CRSF_TX_MODULE
    bool IsArmed() override { return CRSF_to_BIT(ChannelData[4]); } // AUX1
    void handleInput() override;
    void handleOutput(int receivedBytes);

    static HardwareSerial Port;
    static Stream *PortSecondary; // A second UART used to mirror telemetry out on the TX, not read from

    static uint8_t modelId;         // The model ID as received from the Transmitter
    static bool ForwardDevicePings; // true if device pings should be forwarded OTA
    static bool elrsLUAmode;

    static uint32_t GoodPktsCountResult; // need to latch the results
    static uint32_t BadPktsCountResult;  // need to latch the results

    static void makeLinkStatisticsPacket(uint8_t *buffer);

    /**
     * @brief 将扩展 CRSF 帧复制到遥控器 UART 的发送队列。
     * @param type CRSF 帧类型，须为扩展帧。
     * @param data 有效载荷，调用结束后可复用。
     * @param len 有效载荷字节数，最多为 CRSF_MAX_PACKET_LEN 减去 6 字节帧开销。
     * @param destination 扩展头中的目标设备地址。
     * @param syncByte 串口帧首字节，默认使用 3.x 的遥控器地址。
     * @note 复用遥测队列的锁和容量处理，待下一个 UART 发送窗口发送。
     */
    static void packetQueueExtended(uint8_t type, const void *data, uint8_t len,
                                    crsf_addr_e destination = CRSF_ADDRESS_RADIO_TRANSMITTER,
                                    uint8_t syncByte = CRSF_ADDRESS_RADIO_TRANSMITTER);

    void setPacketInterval(int32_t PacketInterval) override;
    void JustSentRFpacket() override;
    void sendTelemetryToTX(uint8_t *data) override;

    static uint8_t getModelID() { return modelId; }

    uint8_t GetMaxPacketBytes() const override { return maxPacketBytes; }
    static uint32_t GetCurrentBaudRate() { return UARTrequestedBaud; }
    static bool isHalfDuplex() { return halfDuplex; }
    int getMinPacketInterval() const override;

private:
    inBuffer_U inBuffer = {};

    /// OpenTX mixer sync ///
    volatile uint32_t dataLastRecv = 0;
    volatile int32_t OpenTXsyncOffset = 0;
    volatile int32_t OpenTXsyncWindow = 0;
    volatile int32_t OpenTXsyncWindowSize = 0;
    uint32_t OpenTXsyncLastSent = 0;

    /// UART Handling ///
    uint8_t SerialInPacketPtr = 0; // index where we are reading/writing
    static bool halfDuplex;
    bool transmitting = false;
    uint32_t GoodPktsCount = 0;
    uint32_t BadPktsCount = 0;
    uint32_t UARTwdtLastChecked = 0;
    uint8_t maxPacketBytes = CRSF_MAX_PACKET_LEN;
    uint8_t maxPeriodBytes = CRSF_MAX_PACKET_LEN;

    static uint8_t UARTcurrentBaudIdx;
    static uint32_t UARTrequestedBaud;

#if defined(PLATFORM_ESP32)
    bool UARTinverted = false;
#endif

    void sendSyncPacketToTX();
    void adjustMaxPacketSize();
    void duplex_set_RX() const;
    void duplex_set_TX() const;
    void RcPacketToChannelsData();
#if defined(ELRS_TX_UART_UID)
    /**
     * @brief 处理遥控器 UART 发给本地 TX 的 UID 读写帧。
     * @param header 已通过 UART 外层 CRC 校验的扩展帧。
     * @return UID 子命令返回 true，其他帧返回 false。
     */
    bool processUidCommand(crsf_ext_header_t &header);
#endif
    bool processInternalCrsfPackage(uint8_t *package);
    void alignBufferToSync(uint8_t startIdx);
    bool ProcessPacket();
    bool UARTwdt();
    uint32_t autobaud();
    void flush_port_input();
#endif
};

#endif
