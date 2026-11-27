#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/hwinfo.h>
#include <zephyr/sys/byteorder.h>
#include <esb.h> // ESB wireless communication library.
#include <errno.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <string.h>
#include "serialMessages.h"
#include "UHFMessages.h"
#include "ESBSessionAddress.h"
#include "git_revision.h"

LOG_MODULE_REGISTER(wireless_programmer, LOG_LEVEL_INF);

// Get node identifier for a /chosen node property.
#define UART_NODE DT_NODELABEL(uart20)

#define FEM_PDN_PIN 0

// Base station ID sent to the tag, which addresses its messages to it. Taken from the SoC's factory device ID so
// every programmer is different.
static uint32_t programmer_id;

// PAIR_ACK status.
#define PAIR_STATUS_HOST_PRESENT    0
#define PAIR_STATUS_NO_HOST         1

// The nRF21540's LNA gain inflates the radio's RSSI sample, so it is taken off to give dBm at the antenna.
#ifdef CONFIG_MPSL_FEM_NRF21540_RX_GAIN_DB
#define FEM_RX_GAIN_DB              CONFIG_MPSL_FEM_NRF21540_RX_GAIN_DB
#else
#define FEM_RX_GAIN_DB              0
#endif

// Pass-through chunks fill a whole radio packet after the header, 238 bytes.
#define PASSTHROUGH_CHUNK_LEN       (PICOFIX_MAX_PACKET - sizeof(picofix32UHFHeader_t))

// Bench test for the firmware update confirm. After the reboot request (F4) is passed on, the next CONNECT_ACK from the
// PC is dropped as if its radio send failed, so the rebooted tag has to retry pairing while the PC thinks it is
// connected. Off unless built with -DEXTRA_CFLAGS=-DWP_TEST_DROP_CONFIRM_CONNECT_ACK=1.
#ifndef WP_TEST_DROP_CONFIRM_CONNECT_ACK
#define WP_TEST_DROP_CONFIRM_CONNECT_ACK 0
#endif

#if WP_TEST_DROP_CONFIRM_CONNECT_ACK
#define PC_TAG_COMMAND_FW_REBOOT    0x00F4
#define PC_TAG_COMMAND_CONNECT_ACK  0x00B3

static bool test_drop_connect_ack;

// The PC's message for the tag starts with its own header then the command, both little-endian.
static bool test_drop_message(const uint8_t *data, uint16_t length)
{
    if (length < 4) {
        return false;
    }

    uint16_t command = sys_get_le16(&data[2]);

    if (command == PC_TAG_COMMAND_FW_REBOOT) {
        test_drop_connect_ack = true;
        LOG_WRN("TEST: the next CONNECT_ACK will be dropped");
    } else if (test_drop_connect_ack && command == PC_TAG_COMMAND_CONNECT_ACK) {
        test_drop_connect_ack = false;
        LOG_WRN("TEST: CONNECT_ACK dropped");
        return true;
    }
    return false;
}
#endif

// Bench test for a lost firmware update end reply. The tag's first F2 ACK is dropped instead of being passed to the PC,
// and the session ended as if it had been lost on the radio, so the PC has to expect the tag back without it. Off unless
// built with -DEXTRA_CFLAGS=-DWP_TEST_DROP_FW_END_ACK=1.
#ifndef WP_TEST_DROP_FW_END_ACK
#define WP_TEST_DROP_FW_END_ACK 0
#endif

#if WP_TEST_DROP_FW_END_ACK
#define TAG_PC_COMMAND_FW_END_ACK   0x00F2

static bool test_fw_end_ack_dropped;

// The tag's message for the PC starts with its own header then the command, both little-endian.
static bool test_drop_tag_message(const uint8_t *data, uint16_t length)
{
    if (test_fw_end_ack_dropped || length < 4 || sys_get_le16(&data[2]) != TAG_PC_COMMAND_FW_END_ACK) {
        return false;
    }
    test_fw_end_ack_dropped = true;
    LOG_WRN("TEST: F2 ACK dropped");
    return true;
}
#endif

// Bench tests for a bad or slow PC link during a tag session. Each acts once, on the first PC frame carrying the given
// tag command, for example 0xF1 for a firmware block or 0xF4 for the reboot request. Off unless built with
// -DEXTRA_CFLAGS=-DWP_TEST_CORRUPT_PC_COMMAND=<command> (a payload byte is flipped as if corrupted on the serial line,
// so the WP should send CRC_FAIL and take the PC's resend) or -DWP_TEST_LATE_PC_COMMAND=<command> (the frame is put back
// in the RX queue and treated as not having arrived in time, so the WP should end only the tag session and must not
// take the late frame as the next reply or keep-alive ACK).
#ifndef WP_TEST_CORRUPT_PC_COMMAND
#define WP_TEST_CORRUPT_PC_COMMAND 0
#endif
#ifndef WP_TEST_LATE_PC_COMMAND
#define WP_TEST_LATE_PC_COMMAND 0
#endif

#if WP_TEST_CORRUPT_PC_COMMAND || WP_TEST_LATE_PC_COMMAND
// The PC frame's six-byte header is followed by its message for the tag: that message's own header then the command.
#define TEST_PC_FRAME_COMMAND_OFFSET 8

static bool test_pc_frame_is(const uint8_t *frame, uint16_t length, uint16_t command, bool *done)
{
    if (*done || length < TEST_PC_FRAME_COMMAND_OFFSET + 2 + 2 /* checksum */ ||
        sys_get_le16(&frame[TEST_PC_FRAME_COMMAND_OFFSET]) != command) {
        return false;
    }
    *done = true;
    return true;
}
#endif

#if WP_TEST_CORRUPT_PC_COMMAND
static bool test_pc_frame_corrupted;
#endif

#if WP_TEST_LATE_PC_COMMAND
static bool test_pc_frame_late;
#endif

// Bench test for how soon after power-on a PC can talk to the WP, to size a boot-time wait for MCUboot serial
// recovery. Run with scripts/measure_com_port.ps1, which opens the port and sends bytes as soon as it appears. The
// uptime and value of the first byte received, and the reset cause, are logged once and sent back to the PC as a text
// line the script prints, so no debugger is needed. Off unless built with -DEXTRA_CFLAGS=-DWP_TEST_FIRST_PC_BYTE=1.
#ifndef WP_TEST_FIRST_PC_BYTE
#define WP_TEST_FIRST_PC_BYTE 0
#endif

#if WP_TEST_FIRST_PC_BYTE
static volatile uint32_t test_first_pc_byte_ms;
static volatile uint8_t test_first_pc_byte_value;
static volatile bool test_first_pc_byte_seen;

static void serial_transmit_raw(const uint8_t *buffer, uint16_t len);

// Called for each byte in the UART interrupt, only records the first
static void test_record_pc_byte(uint8_t value)
{
    if (!test_first_pc_byte_seen) {
        test_first_pc_byte_ms = k_uptime_get_32();
        test_first_pc_byte_value = value;
        test_first_pc_byte_seen = true;
    }
}

static void test_report_first_pc_byte(void)
{
    static bool reported;
    uint32_t reset_cause = 0;
    char line[96];
    int len;

    if (!test_first_pc_byte_seen || reported) {
        return;
    }
    reported = true;

    // No flags set means a power-on reset
    (void)hwinfo_get_reset_cause(&reset_cause);
    LOG_WRN("TEST: first byte from PC 0x%02X %u ms after start, reset cause 0x%08X", test_first_pc_byte_value,
            test_first_pc_byte_ms, reset_cause);
    len = snprintk(line, sizeof(line), "\r\nWPTEST first_byte_ms=%u value=0x%02X reset_cause=0x%08X\r\n",
                   test_first_pc_byte_ms, test_first_pc_byte_value, reset_cause);
    serial_transmit_raw((const uint8_t *)line, (uint16_t)MIN(len, (int)sizeof(line) - 1));
}
#endif

BUILD_ASSERT(CONFIG_ESB_MAX_PAYLOAD_LENGTH >= PICOFIX_MAX_PACKET,
             "CONFIG_ESB_MAX_PAYLOAD_LENGTH must fit a full pass-through packet");

#define TAG_MESSAGE_MAX_LEN         32768

#define TAG_MESSAGE_TIMEOUT_MS      5000    // The tag pings roughly every 2 s, and waits 1 s after PAIR_ACK before its first message.
#define TAG_CHUNK_TIMEOUT_MS        1000
#define TAG_CONT_ACK_TIMEOUT_MS     1000
#define PC_REPLY_TIMEOUT_MS         1000    // nRF54L15 tags listen for 1.3 s after sending, so a later reply is useless.
                                            // CC1120 tags only listen for 1 s, so a reply after ~800 ms misses them.
#define PC_LINK_TIMEOUT_MS          2000
#define ESB_TX_TIMEOUT_MS           100     // Covers every retransmission.
#define IDLE_SERVICE_SLICE_MS       10      // How often blocking waits answer PAIR_INIT.

#define KEEP_ALVIE_INTERVAL_MS  2000
static volatile uint32_t lastMessageTime;

// Radio settings must match the other device
#define RF_CHANNEL              23      // 2423 MHz: between Wi-Fi channels 1 and 6, clear of BLE advertising channel 38 (2426 MHz).
#define RETRANSMIT_COUNT        3
#define RETRANSMIT_DELAY_US     5000

// ESB raises RX_RECEIVED before the ACK is on air, so stay in PRX this long before switching away to let every
// retransmission be ACKed.
#define ACK_GRACE_MS            ((RETRANSMIT_COUNT * RETRANSMIT_DELAY_US) / 1000 + 1)

// ESB address for pipe 0, the only pipe used. 0xE7 rather than 0xA_ bytes so the address doesn't continue the preamble's alternating 1010 pattern.
// Tags pair on the fixed base address, then the session moves to one derived from the tag's seed and both IDs.
static const uint8_t pairing_base_addr[4] = {0xE7, 0xE7, 0xE7, 0xE7};
// PAIR_ACK goes to a fixed address only tags listen on. A programmer's FEM reaches other programmers waiting on the
// pairing address, which would otherwise ESB-ACK its PAIR_ACK whether or not the tag got it. Must match the tag's
// ESB_PAIR_ACK_BASE_ADDR_0.
static const uint8_t pair_ack_base_addr[4] = {0xC2, 0xC2, 0xC2, 0xC2};
static uint8_t session_base_addr[4];
static const uint8_t *radio_base_addr = pairing_base_addr;
static const uint8_t addr_prefix[1] = {0xE7};

// Get device reference from a devicetree node identifier.
static const struct device *uart_dev = DEVICE_DT_GET(UART_NODE);

// FEM PDN pin initialisation.
static const struct device *gpio2_dev = DEVICE_DT_GET(DT_NODELABEL(gpio2));

static serialTXMessage_t serialTXBuffer;
static serialRXMessage_t serialRXBuffer;
K_MSGQ_DEFINE(serial_rx_queue, sizeof(uint8_t),
             SERIAL_RX_MAX_PAYLOAD + sizeof(serialPacketHeader_t) + 2, 1);
static atomic_t serial_rx_overflow;

// Received radio packets, drained from the ESB event handler. Deep enough to hold a tag's back-to-back chunks.
K_MSGQ_DEFINE(radio_rx_queue, sizeof(struct esb_payload), 16, 1);
static K_SEM_DEFINE(tx_done_sem, 0, 1);
static volatile bool tx_ok;

enum programmer_state {
    DISCONNECTED,       // No PC link.
    WAIT_FOR_TAG_PAIR,  // PC connected, waiting for a tag's PAIR_INIT.
    TAG_SESSION         // Passing messages between the paired tag and the PC.
};
static volatile enum programmer_state programmer_state = DISCONNECTED;

// Set once a tag has been sent PAIR_ACK, so its following packets are left queued for the session.
static bool session_pending;
static uint32_t session_tag_id;

// The tag's current pass-through message, assembled from its chunks.
static uint8_t tag_message[TAG_MESSAGE_MAX_LEN];

// Bytes of tag_message received so far, and how many of them the UART interrupt has sent on to the PC. The PC is sent
// each chunk as it arrives, rather than waiting for the whole message.
static atomic_t stream_received;
static atomic_t stream_sent;

static void service_radio_idle(void);

/*
    PicoFix CRC: two running sums over everything after the tag byte and the CRC itself, stored in bytes 1 and 2.
*/
static void picofix_calculate_crc(uint8_t *message, uint16_t length)
{
    message[1] = 0;
    message[2] = 0;
    for (uint16_t i = 3; i < length; i++) {
        message[1] += message[i];
        message[2] += message[1];
    }
}

static bool picofix_crc_ok(const uint8_t *message, uint16_t length)
{
    uint8_t check_a = 0;
    uint8_t check_b = 0;

    for (uint16_t i = 3; i < length; i++) {
        check_a += message[i];
        check_b += check_a;
    }
    return check_a == message[1] && check_b == message[2];
}

/*
    Serial packet transmission/reception helpers.
*/
static void serial_transmit_raw(const uint8_t *buffer, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++) {
        uart_poll_out(uart_dev, buffer[i]);
    }

    lastMessageTime = k_uptime_get_32();
}

static void serial_transmit_packet()
{
    uint8_t checkA = 0;
    uint8_t checkB = 0;

    // calc checksum over the six-byte header and payload
    for(uint16_t i = 0; i < serialTXBuffer.header.u16length + sizeof(serialPacketHeader_t); i++){
        checkA += serialTXBuffer.blob[i];
        checkB += checkA;
    }

    // add checksum to end of message
    serialTXBuffer.blob[serialTXBuffer.header.u16length + sizeof(serialPacketHeader_t)] = checkA;
    serialTXBuffer.blob[serialTXBuffer.header.u16length + sizeof(serialPacketHeader_t) + 1] = checkB;

    serial_transmit_raw(serialTXBuffer.blob, serialTXBuffer.header.u16length + sizeof(serialPacketHeader_t) + 2);
}

// Baud rate for a SERIAL_BAUD_ code, or 0 if the code isn't known.
static uint32_t serial_baud_rate(uint8_t code)
{
    switch (code) {
    case SERIAL_BAUD_57600:
        return 57600;
    case SERIAL_BAUD_76800:
        return 76800;
    case SERIAL_BAUD_115200:
        return 115200;
    case SERIAL_BAUD_1M:
        return 1000000;
    case SERIAL_BAUD_2M:
        return 2000000;
    default:
        return 0;
    }
}

static bool serial_set_baud(uint32_t baudrate)
{
    struct uart_config cfg;

    if (uart_config_get(uart_dev, &cfg) != 0) {
        LOG_ERR("Failed to read UART config");
        return false;
    }
    if (cfg.baudrate == baudrate) {
        return true;
    }

    cfg.baudrate = baudrate;
    if (uart_configure(uart_dev, &cfg) != 0) {
        LOG_ERR("Failed to set UART to %u baud", baudrate);
        return false;
    }

    // Anything received around the switch was at the wrong rate.
    k_msgq_purge(&serial_rx_queue);
    return true;
}

static void serial_callback(const struct device *dev, void *user_data)
{
    uint8_t rx_byte;

    ARG_UNUSED(user_data);

    if (!uart_irq_update(dev)) {
        return;
    }

    if (uart_irq_rx_ready(dev)) {
        while (uart_fifo_read(dev, &rx_byte, 1) == 1) {
#if WP_TEST_FIRST_PC_BYTE
            test_record_pc_byte(rx_byte);
#endif
            if (k_msgq_put(&serial_rx_queue, &rx_byte, K_NO_WAIT) != 0) {
                atomic_set(&serial_rx_overflow, 1);
            }
        }
    }

    if (uart_irq_tx_ready(dev)) {
        atomic_val_t sent = atomic_get(&stream_sent);
        atomic_val_t pending = atomic_get(&stream_received) - sent;

        if (pending > 0) {
            atomic_add(&stream_sent, uart_fifo_fill(dev, &tag_message[sent], pending));
        } else {
            uart_irq_tx_disable(dev);
        }
    }
}

// Starts a new tag message, only called once the last one has been flushed.
static void serial_stream_reset(void)
{
    atomic_set(&stream_sent, 0);
    atomic_set(&stream_received, 0);
}

// Lets the UART interrupt send the first length bytes of tag_message.
static void serial_stream_add(uint16_t length)
{
    atomic_set(&stream_received, length);
    uart_irq_tx_enable(uart_dev);
}

// Waits until everything added has been handed to the UART, before anything else is sent or a reply is waited for.
static void serial_stream_flush(void)
{
    while (atomic_get(&stream_sent) != atomic_get(&stream_received)) {
        k_sleep(K_MSEC(1));
    }
    lastMessageTime = k_uptime_get_32();
}

static void serial_send_crc_fail(void)
{
    serialTXBuffer.header.u16messageType = SERIAL_TX_CRC_FAIL;
    serialTXBuffer.header.u16length = SERIAL_TX_CRC_FAIL_LEN;
    serial_transmit_packet();
}

// Waits for a complete frame from the PC with a good checksum. A corrupted frame means the PC is still there, so it is
// dropped and the wait carries on. With report_corrupt the PC is told, which makes it resend, and the wait restarts.
// The tag's own timeout bounds how long a session can keep retrying.
static bool serial_receive_packet(uint32_t timeout_ms, bool report_corrupt)
{
    uint32_t start_ms = k_uptime_get_32();
    uint16_t msg_idx = 0;
    uint16_t expected_len = 0;
    uint8_t rx_byte;

    while (true) {
        uint32_t elapsed_ms = (uint32_t)(k_uptime_get_32() - start_ms);

        if (elapsed_ms >= timeout_ms) {
            return false;
        }

        uint32_t remaining_ms = timeout_ms - elapsed_ms;

        if (atomic_get(&serial_rx_overflow)) {
            atomic_set(&serial_rx_overflow, 0);
            k_msgq_purge(&serial_rx_queue);
            LOG_WRN("Serial RX queue overflow");
            // Bytes were lost, so whatever was being received is corrupt
            msg_idx = 0;
            expected_len = 0;
            if (report_corrupt) {
                serial_send_crc_fail();
                start_ms = k_uptime_get_32();
            }
            continue;
        }

        // Wait in short slices so a tag's PAIR_INIT is still answered while the PC is slow to reply.
        if (k_msgq_get(&serial_rx_queue, &rx_byte, K_MSEC(MIN(remaining_ms, IDLE_SERVICE_SLICE_MS))) != 0) {
            service_radio_idle();
            continue;
        }

        if (msg_idx == 0) {
            if (rx_byte == (SERIAL_RX_HEADER & 0xFF)) {
                serialRXBuffer.blob[msg_idx++] = rx_byte;
            }
            continue;
        }

        if (msg_idx == 1) {
            if (rx_byte == ((SERIAL_RX_HEADER >> 8) & 0xFF)) {
                serialRXBuffer.blob[msg_idx++] = rx_byte;
            } else {
                msg_idx = (rx_byte == (SERIAL_RX_HEADER & 0xFF)) ? 1 : 0;
            }
            continue;
        }

        serialRXBuffer.blob[msg_idx++] = rx_byte;
        bool corrupt = false;

        if (msg_idx == sizeof(serialPacketHeader_t)) {
            if (serialRXBuffer.header.u16length > SERIAL_RX_MAX_PAYLOAD) {
                corrupt = true;
            } else {
                expected_len = serialRXBuffer.header.u16length + sizeof(serialPacketHeader_t) + 2;
            }
        }

        if (expected_len != 0 && msg_idx == expected_len) {
            uint8_t check_a = 0;
            uint8_t check_b = 0;

#if WP_TEST_CORRUPT_PC_COMMAND
            if (report_corrupt && test_pc_frame_is(serialRXBuffer.blob, expected_len, WP_TEST_CORRUPT_PC_COMMAND,
                                                   &test_pc_frame_corrupted)) {
                serialRXBuffer.blob[expected_len - 3] ^= 0x01;
                LOG_WRN("TEST: PC frame for command 0x%04X corrupted", WP_TEST_CORRUPT_PC_COMMAND);
            }
#endif

            for (uint16_t i = 0;
                 i < expected_len - 2; i++) {
                check_a += serialRXBuffer.blob[i];
                check_b += check_a;
            }

            if (check_a == serialRXBuffer.blob[expected_len - 2] &&
                check_b == serialRXBuffer.blob[expected_len - 1]) {
                return true;
            }

            corrupt = true;
        }

        if (corrupt) {
            LOG_WRN("Corrupt frame from PC");
            msg_idx = 0;
            expected_len = 0;
            if (report_corrupt) {
                serial_send_crc_fail();
                // The resend needs its own time to arrive
                start_ms = k_uptime_get_32();
            }
        }
    }
}

/*
    FEM initialisation.
*/
static int fem_pdn_init(void)
{
    int err;

    // Ensure that GPIO device is ready to be utilised prior to configuration.
    if (!device_is_ready(gpio2_dev)) { // GPIO2.00 corresponds to FEM PDN. This is handled manually since Nordic doesn't support FEM controls split across multiple GPIO ports.
        LOG_ERR("GPIO2 not ready");
        return -ENODEV;
    }

    err = gpio_pin_configure(gpio2_dev, FEM_PDN_PIN, GPIO_OUTPUT_LOW); // COnfigure GPIO2.00 as an output in the low state.
    if (err) {
        LOG_ERR("Failed to configure FEM PDN: %d", err);
        return err;
    }

    // Bring nRF21540 out of power-down. MPSL will not control PDN because pdn_gpios is deliberately absent from FEM devicetree node.
    err = gpio_pin_set(gpio2_dev, FEM_PDN_PIN, 1); // Set the pin into its logically active state.
    if (err) {
        LOG_ERR("Failed to enable FEM PDN: %d", err);
        return err;
    }

    // Allow the FEM to leave power-down before any radio activity by setting a conservative settling time.
    k_sleep(K_MSEC(1));
    LOG_INF("nRF21540 PDN enabled on P2.00");
    return 0; // Successful return.
}

/*
    Programmer ID.
*/
static int programmer_id_init(void)
{
    uint8_t device_id[8];

    // nRF hwinfo returns the 64-bit FICR DEVICEID big-endian, so the last four bytes are DEVICEID[0].
    if (hwinfo_get_device_id(device_id, sizeof(device_id)) != sizeof(device_id)) {
        LOG_ERR("Failed to read device ID");
        return -EIO;
    }

    programmer_id = sys_get_be32(&device_id[4]);
    LOG_INF("Programmer ID 0x%08X", programmer_id);
    return 0;
}

/*
        ESB event handler.
*/
static void esb_eventhandler(const struct esb_evt *event)
{
    static struct esb_payload payload;

    switch (event->evt_id) {
    case ESB_EVENT_RX_RECEIVED:
        while (esb_read_rx_payload(&payload) == 0) {
            if (k_msgq_put(&radio_rx_queue, &payload, K_NO_WAIT) != 0) {
                LOG_WRN("Radio RX queue full, packet dropped");
            }
        }
        break;

    case ESB_EVENT_TX_SUCCESS:
        tx_ok = true;
        k_sem_give(&tx_done_sem);
        break;

    case ESB_EVENT_TX_FAILED:
        tx_ok = false;
        k_sem_give(&tx_done_sem);
        break;

    default:
        break;
    }
}

static int esb_radio_init(enum esb_mode mode)
{
    int err;
    // Create configuration with default parameters initially.
    struct esb_config config = ESB_DEFAULT_CONFIG;
    // Set specific configuration information (i.e. mode, event handling, auto-acknowledgement).
    config.mode = mode;
    config.event_handler = esb_eventhandler; // Manually link event handling function.
    config.selective_auto_ack = true; // Every packet transmitted requires acknowledgement
    config.bitrate = ESB_BITRATE_4MBPS;
    config.retransmit_count = RETRANSMIT_COUNT;
    config.retransmit_delay = RETRANSMIT_DELAY_US;

    err = esb_init(&config); // Initialise ESB module.
    if (err) {
        LOG_ERR("esb_init failed: %d", err);
        return err;
    }

    err = esb_set_base_address_0(radio_base_addr); // Set base addresss of pipe 0.
    if (err) {
        LOG_ERR("base address 0 failed: %d", err);
        return err;
    }

    err = esb_set_prefixes(addr_prefix, ARRAY_SIZE(addr_prefix)); // Single prefix, so only pipe 0 is enabled.
    if (err) {
        LOG_ERR("prefix configuration failed: %d", err);
        return err;
    }

    err = esb_set_rf_channel(RF_CHANNEL);
    if (err) {
        LOG_ERR("Failed to set RF channel: %d", err);
        return err;
    }

    if (mode == ESB_MODE_PRX) { // RX is interrupt-based so it needs to be manually enabled/disabled unlike TX.
        err = esb_start_rx();
        if (err) {
            LOG_ERR("Failed to start ESB RX: %d", err);
            return err;
        }
        LOG_DBG("ESB initialised as PRX");
    } else {
        LOG_DBG("ESB initialised as PTX"); // No additional steps since ESB transmissions can be called on-demand in automatic mode (which we are using).
    }
    return 0;
}

/*
        ESB mode switching.
*/
static int esb_switch_mode(enum esb_mode current_mode, enum esb_mode new_mode)
{
    int err;

    if (current_mode == ESB_MODE_PRX) {
        err = esb_stop_rx(); // RX needs to be stopped manually since it runs continuously in the background.
        if (err && err != -EALREADY) {
            LOG_ERR("Failed to stop ESB RX: %d", err);
            return err;
        }
    }

    esb_disable(); // Disable ESB module and flush FIFO.

    // Initialise the tag in the new ESB mode.
    err = esb_radio_init(new_mode);
    if (err) {
        LOG_ERR("Failed to initialise new ESB mode: %d", err);
        return err;
    }
    return 0;
}

// Moves pipe 0 to a new base address, staying in PRX.
static void radio_set_base_address(const uint8_t *addr)
{
    radio_base_addr = addr;
    if (esb_switch_mode(ESB_MODE_PRX, ESB_MODE_PRX)) {
        LOG_ERR("Failed to change ESB address");
    }
}

/*
    Radio send/receive. The programmer sits in PRX and only switches to PTX to send, so the tag's ACKs stay empty.
*/
static int8_t tag_rssi_dbm;

// Records the dBm a tag's packet was received at, for the next pass-through message sent to it. ESB gives the radio's
// RSSI sample as a positive number meaning -dBm.
static void record_tag_rssi(const struct esb_payload *packet)
{
    int dbm = -(int)(uint8_t)packet->rssi - FEM_RX_GAIN_DB;

    tag_rssi_dbm = (int8_t)MAX(dbm, INT8_MIN);
}

// Sends to tx_addr, then goes back to receiving on the address it was receiving on.
static bool radio_send(picofix32UHFTagRX_t *message, const uint8_t *tx_addr)
{
    struct esb_payload payload = {
        .pipe = 0,
        .noack = false,
    };
    uint16_t length = sizeof(picofix32UHFHeader_t) + message->header.u16length;
    const uint8_t *rx_addr = radio_base_addr;
    bool sent = false;

    if (length > sizeof(payload.data)) {
        LOG_ERR("Message to tag too long, %u bytes", length);
        return false;
    }

    picofix_calculate_crc((uint8_t *)message, length);
    memcpy(payload.data, message, length);
    payload.length = length;

    // Let the ACK for the packet that prompted this (and any retransmissions) go out before leaving PRX.
    k_sleep(K_MSEC(ACK_GRACE_MS));

    radio_base_addr = tx_addr;
    if (esb_switch_mode(ESB_MODE_PRX, ESB_MODE_PTX) == 0) {
        k_sem_reset(&tx_done_sem);
        if (esb_write_payload(&payload) == 0 &&
            k_sem_take(&tx_done_sem, K_MSEC(ESB_TX_TIMEOUT_MS)) == 0) {
            sent = tx_ok;
        }
    }

    radio_base_addr = rx_addr;
    if (esb_switch_mode(ESB_MODE_PTX, ESB_MODE_PRX)) {
        LOG_ERR("Failed to return to PRX");
    }
    return sent;
}

// Returns the packet as a PicoFix tag message if it is well formed, otherwise NULL.
static const picofix32UHFTagTX_t *tag_message_from_packet(const struct esb_payload *packet)
{
    const picofix32UHFTagTX_t *message = (const picofix32UHFTagTX_t *)packet->data;

    if (packet->length < sizeof(picofix32UHFHeader_t) ||
        message->header.u8picofixTag != UHF_PICOFIX_32_TAG ||
        packet->length != sizeof(picofix32UHFHeader_t) + message->header.u16length ||
        !picofix_crc_ok(packet->data, packet->length)) {
        return NULL;
    }
    return message;
}

// Waits for a message from the session tag, ignoring anything else. Returns NULL on timeout.
static const picofix32UHFTagTX_t *receive_from_tag(struct esb_payload *packet, uint32_t timeout_ms)
{
    int64_t deadline = k_uptime_get() + timeout_ms;

    while (true) {
        int64_t remaining_ms = deadline - k_uptime_get();

        if (remaining_ms <= 0 || k_msgq_get(&radio_rx_queue, packet, K_MSEC(remaining_ms)) != 0) {
            return NULL;
        }

        const picofix32UHFTagTX_t *message = tag_message_from_packet(packet);

        if (message != NULL &&
            message->header.u32senderID == session_tag_id &&
            message->header.u32receiverID == programmer_id) {
            record_tag_rssi(packet);
            return message;
        }
        LOG_WRN("Ignoring packet that isn't from the session tag");
    }
}

/*
    Pairing. The tag only tries once per boot and listens for 200 ms, so PAIR_INIT is answered from the main loop and
    from every blocking serial wait.
*/
static bool send_pair_ack(uint32_t tag_id, uint8_t status)
{
    picofix32UHFTagRX_t ack = {0};

    ack.header.u8picofixTag = UHF_PICOFIX_32_BS;
    ack.header.u8messageType = PICOFIX_V3_CONFIG_ACK;
    ack.header.u32senderID = programmer_id;
    ack.header.u32receiverID = tag_id;
    ack.header.u16length = sizeof(picofix32UHF_pairAck_t);
    ack.message.pairAck.u8status = status;
    ack.message.pairAck.u32maxBufferSize = TAG_MESSAGE_MAX_LEN;

    if (!radio_send(&ack, pair_ack_base_addr)) {
        LOG_WRN("Tag 0x%08X didn't ACK PAIR_ACK", tag_id);
        return false;
    }
    return true;
}

static void service_radio_idle(void)
{
    struct esb_payload packet;

    if (programmer_state == TAG_SESSION || session_pending) {
        return;
    }

    while (k_msgq_get(&radio_rx_queue, &packet, K_NO_WAIT) == 0) {
        const picofix32UHFTagTX_t *message = tag_message_from_packet(&packet);

        if (message == NULL ||
            message->header.u8messageType != PICOFIX_V3_CONFIG_INIT ||
            packet.length != PICOFIX_32_MESSAGE_SIZE_PAIR_INIT) {
            continue; // Only PAIR_INIT needs an answer outside a session.
        }

        uint32_t tag_id = message->header.u32senderID;

        record_tag_rssi(&packet);

        if (programmer_state != WAIT_FOR_TAG_PAIR) {
            LOG_INF("Tag 0x%08X refused, no PC connected", tag_id);
            send_pair_ack(tag_id, PAIR_STATUS_NO_HOST);
            continue;
        }

        LOG_INF("Tag 0x%08X pairing", tag_id);
        if (send_pair_ack(tag_id, PAIR_STATUS_HOST_PRESENT)) {
            // The tag moves to the session address once it has ACKed PAIR_ACK, and waits 1 s before sending on it.
            ESBSession_baseAddress(pairing_base_addr, message->message.pairInit.u16channelHoppingSeed, programmer_id,
                                   tag_id, session_base_addr);
            radio_set_base_address(session_base_addr);
            session_tag_id = tag_id;
            session_pending = true;
            return; // Leave the tag's following packets queued for the session.
        }
    }
}

// Ends the accepted or running session, going back to the pairing address for the next tag.
static void end_session(void)
{
    if (!session_pending) {
        return;
    }
    session_pending = false;
    k_msgq_purge(&radio_rx_queue);
    radio_set_base_address(pairing_base_addr);
}

// Sleeps while still answering PAIR_INIT.
static void idle_wait(uint32_t ms)
{
    int64_t end = k_uptime_get() + ms;

    while (k_uptime_get() < end) {
        service_radio_idle();
        k_sleep(K_MSEC(IDLE_SERVICE_SLICE_MS));
    }
}

/*
    Tag session.
*/

// Assembles the tag's next message: any TAG_PASSTHROUGH_CONT chunks (only ESB-ACKed), then TAG_PASSTHROUGH.
// The tag builds its pass-through messages as complete PC frames, so each chunk is streamed to the PC unchanged as it
// arrives. Returns its length, or -1 if the tag goes quiet or sends something else, in which case the PC has been sent
// part of it.
static int receive_tag_passthrough(void)
{
    struct esb_payload packet;
    uint16_t length = 0;
    uint32_t timeout_ms = TAG_MESSAGE_TIMEOUT_MS;

    serial_stream_reset();

    while (true) {
        const picofix32UHFTagTX_t *message = receive_from_tag(&packet, timeout_ms);

        if (message == NULL) {
            LOG_WRN("Tag message timed out");
            return -1;
        }

        if (message->header.u8messageType != PICOFIX_V3_TAG_PASSTHROUGH &&
            message->header.u8messageType != PICOFIX_V3_TAG_PASSTHROUGH_CONT) {
            LOG_WRN("Unexpected tag message type 0x%02X", message->header.u8messageType);
            return -1;
        }

#if WP_TEST_DROP_FW_END_ACK
        // Only the start of a message holds its command, and nothing of it has reached the PC yet
        if (length == 0 && test_drop_tag_message(message->message.blob, message->header.u16length)) {
            return -1;
        }
#endif

        if (length + message->header.u16length > sizeof(tag_message)) {
            LOG_WRN("Tag message too long");
            return -1;
        }

        memcpy(&tag_message[length], message->message.blob, message->header.u16length);
        length += message->header.u16length;
        serial_stream_add(length);

        if (message->header.u8messageType == PICOFIX_V3_TAG_PASSTHROUGH) {
            return length;
        }
        timeout_ms = TAG_CHUNK_TIMEOUT_MS;
    }
}

// Sends a PC message to the tag as BASE_PASSTHROUGH_CONT chunks, each answered by the tag's BASE_CONT_ACK, then a
// final BASE_PASSTHROUGH.
static bool send_tag_passthrough(const uint8_t *data, uint16_t length)
{
    picofix32UHFTagRX_t message = {0};
    struct esb_payload packet;

#if WP_TEST_DROP_CONFIRM_CONNECT_ACK
    if (test_drop_message(data, length)) {
        return false;
    }
#endif

    message.header.u8picofixTag = UHF_PICOFIX_32_BS;
    message.header.u32senderID = programmer_id;
    message.header.u32receiverID = session_tag_id;

    // The PC leaves a placeholder in its pass-through header for the dBm the tag's last packet was received at, which
    // the tag reports back in its keep-alive ping. Only the first packet starts with that header, in any later one
    // the same bytes are part of the message.
    bool first_packet = true;

    while (length > PASSTHROUGH_CHUNK_LEN) {
        message.header.u8messageType = PICOFIX_V3_BASE_PASSTHROUGH_CONT;
        message.header.u16length = PASSTHROUGH_CHUNK_LEN;
        memcpy(&message.message.basePassThrough, data, PASSTHROUGH_CHUNK_LEN);
        if (first_packet) {
            message.message.basePassThrough.header.i8baseRSSI = tag_rssi_dbm;
            first_packet = false;
        }

        if (!radio_send(&message, session_base_addr)) {
            return false;
        }

        const picofix32UHFTagTX_t *ack = receive_from_tag(&packet, TAG_CONT_ACK_TIMEOUT_MS);

        if (ack == NULL || ack->header.u8messageType != PICOFIX_V3_BASE_CONT_ACK) {
            LOG_WRN("No BASE_CONT_ACK from tag");
            return false;
        }

        data += PASSTHROUGH_CHUNK_LEN;
        length -= PASSTHROUGH_CHUNK_LEN;
    }

    message.header.u8messageType = PICOFIX_V3_BASE_PASSTHROUGH;
    message.header.u16length = length;
    memcpy(&message.message.basePassThrough, data, length);
    if (first_packet && (length >= sizeof(picofixV3_passThroughReceiveHeader_t))) {
        message.message.basePassThrough.header.i8baseRSSI = tag_rssi_dbm;
    }
    return radio_send(&message, session_base_addr);
}

// Forwards each tag message to the PC and the PC's reply to the tag, until the PC sends PASS_THROUGH_DISCONNECT or
// either side stops responding. Leaves programmer_state set for what comes next.
static void run_tag_session(void)
{
    LOG_INF("Tag 0x%08X session started", session_tag_id);

    while (true) {
        // A late reply from an earlier session, or a duplicate the PC resent after a CRC_FAIL, mustn't be taken as the
        // reply to this message. Done before streaming starts, as the PC can't reply to this message before then.
        k_msgq_purge(&serial_rx_queue);

        int length = receive_tag_passthrough();

        // The PC's reply time only starts once it has the whole message.
        serial_stream_flush();

        if (length < 0) {
            programmer_state = WAIT_FOR_TAG_PAIR;
            break;
        }

        if (!serial_receive_packet(PC_REPLY_TIMEOUT_MS, true)) {
            // The PC may only be slow, the keep-alive finds out whether it has gone.
            LOG_WRN("No reply from PC");
            programmer_state = WAIT_FOR_TAG_PAIR;
            break;
        }

#if WP_TEST_LATE_PC_COMMAND
        uint16_t frame_len = serialRXBuffer.header.u16length + sizeof(serialPacketHeader_t) + 2;

        if (test_pc_frame_is(serialRXBuffer.blob, frame_len, WP_TEST_LATE_PC_COMMAND, &test_pc_frame_late)) {
            for (uint16_t i = 0; i < frame_len; i++) {
                if (k_msgq_put(&serial_rx_queue, &serialRXBuffer.blob[i], K_NO_WAIT) != 0) {
                    LOG_WRN("TEST: RX queue full, late frame only partly queued");
                    break;
                }
            }
            LOG_WRN("TEST: PC frame for command 0x%04X treated as late", WP_TEST_LATE_PC_COMMAND);
            LOG_WRN("No reply from PC");
            programmer_state = WAIT_FOR_TAG_PAIR;
            break;
        }
#endif

        uint16_t type = serialRXBuffer.header.u16messageType;

        if (type != SERIAL_RX_PASS_THROUGH && type != SERIAL_RX_PASS_THROUGH_DISCONNECT) {
            LOG_WRN("Unexpected PC message 0x%04X during tag session", type);
            programmer_state = WAIT_FOR_TAG_PAIR;
            break;
        }

        if (!send_tag_passthrough(serialRXBuffer.passThrough.payload, serialRXBuffer.header.u16length)) {
            LOG_WRN("Tag stopped responding");
            programmer_state = WAIT_FOR_TAG_PAIR;
            break;
        }

        // The forwarded message tells the tag to disconnect, so the session ends without further messages.
        if (type == SERIAL_RX_PASS_THROUGH_DISCONNECT) {
            programmer_state = WAIT_FOR_TAG_PAIR;
            break;
        }
    }

    LOG_INF("Tag 0x%08X session ended", session_tag_id);
    end_session();
}

/*
    Main.
*/
int main(void)
{
    serialTXBuffer.header.u16header = SERIAL_TX_HEADER;

    int err;

    LOG_INF("Wireless programmer starting");

    // Confirm that serial peripheral is ready
    if (!device_is_ready(uart_dev)) {
        LOG_ERR("UART device not ready");
        return 0; // Exit if there is an error with the device.
    }

    err = uart_irq_callback_user_data_set(uart_dev, serial_callback, NULL);
    if (err) {
        LOG_ERR("Failed to install UART callback: %d", err);
        return 0;
    }
    uart_irq_rx_enable(uart_dev);

    err = programmer_id_init();
    if (err) {
        return 0;
    }

    // Enable the FEM by manually activating the PDN pin.
    err = fem_pdn_init();
    if (err) {
        LOG_ERR("FEM PDN initialisation failed: %d", err);
        return 0;
    }

    err = esb_radio_init(ESB_MODE_PRX); // Initialise ESB module.
    if (err) {
        LOG_ERR("ESB initialisation failed: %d", err);
        return 0;
    }

    LOG_INF("Wireless programmer waiting for PC");

    // Keep looping over this logic.
    while (1){
#if WP_TEST_FIRST_PC_BYTE
        test_report_first_pc_byte();
#endif
        switch (programmer_state) {
        case DISCONNECTED:
            end_session(); // A tag accepted just before the PC link dropped never gets its session.
            idle_wait(1000); //attempt connection only every second

            // The PC always starts at the standard rate, a faster one is agreed in the pair request.
            if (!serial_set_baud(serial_baud_rate(SERIAL_BAUD_57600))) {
                break;
            }

            serialTXBuffer.header.u16messageType = SERIAL_TX_PAIR_REQUEST;
            serialTXBuffer.header.u16length = SERIAL_TX_PAIR_REQUEST_LEN;
            serialTXBuffer.pairRequest.u8devType = 1;
            serialTXBuffer.pairRequest.u8requestedBaud = SERIAL_BAUD_115200;// SERIAL_BAUD_1M;

            serial_transmit_packet();

            if(!serial_receive_packet(PC_LINK_TIMEOUT_MS, false) ||
                serialRXBuffer.header.u16messageType != SERIAL_RX_PAIR_REQUEST_ACK ||
                serialRXBuffer.header.u16length < 1){
                break;
            }

            uint32_t baudrate = serial_baud_rate(serialRXBuffer.pairRequestAck.u8acceptedBaud);

            if (baudrate == 0 || !serial_set_baud(baudrate)) {
                break;
            }
            // Give the PC time to switch rate before the next message.
            idle_wait(100);

            serialTXBuffer.header.u16messageType = SERIAL_TX_FW_INFO;
            serialTXBuffer.header.u16length = SERIAL_TX_FW_INFO_LEN;
            serialTXBuffer.fwInfo.u32gitRev = GIT_REVISION_HASH;
            serialTXBuffer.fwInfo.u8protocolVer = 0;

            serial_transmit_packet();

            if(!serial_receive_packet(PC_LINK_TIMEOUT_MS, false) ||
                serialRXBuffer.header.u16messageType != SERIAL_RX_FW_INFO_ACK ||
                serialRXBuffer.fwInfoAck.u8status != 0){
                break;
            }
            LOG_INF("PC connected, waiting for tag");
            programmer_state = WAIT_FOR_TAG_PAIR;
            break;

        case WAIT_FOR_TAG_PAIR:
            service_radio_idle();
            if (session_pending) {
                programmer_state = TAG_SESSION;
                break;
            }

            if(k_uptime_get_32() - lastMessageTime > KEEP_ALVIE_INTERVAL_MS){
                serialTXBuffer.header.u16messageType = SERIAL_TX_KEEP_ALIVE;
                serialTXBuffer.header.u16length = SERIAL_TX_KEEP_ALIVE_LEN;

                // A late tag session reply mustn't be taken as the ACK.
                k_msgq_purge(&serial_rx_queue);
                serial_transmit_packet();

                if(!serial_receive_packet(PC_LINK_TIMEOUT_MS, false) || serialRXBuffer.header.u16messageType != SERIAL_RX_KEEP_ALIVE_ACK){
                    LOG_WRN("PC stopped responding");
                    programmer_state = DISCONNECTED;
                    break;
                }
                LOG_DBG("KEEP_ALIVE sent");
            }
            break;

        case TAG_SESSION:
            run_tag_session();
            break;

        default:
            break;
        }
        k_sleep(K_MSEC(10)); // Small break to avoid constantly polling ESB.
    }
    return 0;
}
