/*
 * E003: IQS9151 per-channel delta logger (measurement builds only).
 *
 * Periodically reads the Trackpad Delta Values block (0xC000) of the IQS9151
 * and writes it to the log as CSV-style lines:
 *
 *   E3H,rx=<n>,tx=<n>,interval_ms=<n>          once, after the size is known
 *   E3S,<seq>,<uptime_ms>,<peak>,<tx>,<rx>      every sample (largest |delta|)
 *   E3R,<seq>,<tx>,<d rx0>,<d rx1>,...          every sample and Tx row
 *                                               (CONFIG_IQS9151_PROBE_FULL_FRAME)
 *
 * The work item runs on the system work queue, the same queue the IQS9151
 * driver uses for its frame reads, so the two never use the bus at once.
 * The driver leaves "Force Comms Method" at 0, so the device clock-stretches
 * until its next communication window when we read outside one.
 */

#include <stdio.h>
#include <stdlib.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>

LOG_MODULE_REGISTER(iqs9151_probe, LOG_LEVEL_INF);

#define PROBE_NODE DT_INST(0, azoteq_iqs9151)

#define REG_TOTAL_RXS 0x11E3 /* Total Rxs, followed by Total Txs at 0x11E4 */
#define REG_DELTA 0xC000     /* Trackpad Delta Values, [Tx][Rx], 2 bytes each */
#define MAX_RX 26
#define MAX_BYTES 1012

static const struct i2c_dt_spec probe_i2c = I2C_DT_SPEC_GET(PROBE_NODE);

static struct k_work_delayable probe_work;
static uint8_t frame_buf[MAX_BYTES];
static uint8_t total_rx;
static uint8_t total_tx;
static uint32_t seq;

static int probe_read(uint16_t reg, uint8_t *dst, size_t len) {
    uint8_t addr[2];

    /* Same register address byte order as the IQS9151 driver. */
    sys_put_le16(reg, addr);
    return i2c_write_read_dt(&probe_i2c, addr, sizeof(addr), dst, len);
}

static int probe_read_size(void) {
    uint8_t dims[2];
    int ret = probe_read(REG_TOTAL_RXS, dims, sizeof(dims));

    if (ret != 0) {
        LOG_ERR("E3E,size_read_failed,%d", ret);
        return ret;
    }

    if (dims[0] == 0U || dims[1] == 0U || dims[0] > MAX_RX ||
        (size_t)dims[0] * dims[1] * 2U > sizeof(frame_buf)) {
        LOG_ERR("E3E,bad_size,rx=%u,tx=%u", dims[0], dims[1]);
        return -EINVAL;
    }

    total_rx = dims[0];
    total_tx = dims[1];
    LOG_INF("E3H,rx=%u,tx=%u,interval_ms=%d", total_rx, total_tx,
            CONFIG_IQS9151_PROBE_INTERVAL_MS);
    return 0;
}

static inline int16_t delta_at(uint8_t tx, uint8_t rx) {
    return (int16_t)sys_get_le16(&frame_buf[((size_t)tx * total_rx + rx) * 2U]);
}

static void probe_log_rows(void) {
    /* "E3R," + seq + tx + MAX_RX values of up to 6 chars plus commas */
    char line[24 + MAX_RX * 7];

    for (uint8_t tx = 0; tx < total_tx; tx++) {
        int pos = snprintf(line, sizeof(line), "E3R,%u,%u", seq, tx);

        for (uint8_t rx = 0; rx < total_rx && pos > 0 && pos < (int)sizeof(line); rx++) {
            pos += snprintf(&line[pos], sizeof(line) - pos, ",%d", delta_at(tx, rx));
        }
        LOG_INF("%s", line);
    }
}

static void probe_work_cb(struct k_work *work) {
    ARG_UNUSED(work);

    if (total_rx == 0U && probe_read_size() != 0) {
        goto reschedule;
    }

    const size_t len = (size_t)total_rx * total_tx * 2U;
    const int ret = probe_read(REG_DELTA, frame_buf, len);

    if (ret != 0) {
        LOG_ERR("E3E,delta_read_failed,%d", ret);
        goto reschedule;
    }

    int16_t peak = 0;
    uint8_t peak_tx = 0;
    uint8_t peak_rx = 0;

    for (uint8_t tx = 0; tx < total_tx; tx++) {
        for (uint8_t rx = 0; rx < total_rx; rx++) {
            const int16_t d = delta_at(tx, rx);

            if (abs(d) > abs(peak)) {
                peak = d;
                peak_tx = tx;
                peak_rx = rx;
            }
        }
    }

    LOG_INF("E3S,%u,%u,%d,%u,%u", seq, k_uptime_get_32(), peak, peak_tx, peak_rx);

    if (IS_ENABLED(CONFIG_IQS9151_PROBE_FULL_FRAME)) {
        probe_log_rows();
    }

    seq++;

reschedule:
    k_work_schedule(&probe_work, K_MSEC(CONFIG_IQS9151_PROBE_INTERVAL_MS));
}

static int probe_init(void) {
    if (!i2c_is_ready_dt(&probe_i2c)) {
        LOG_ERR("E3E,i2c_not_ready");
        return 0;
    }

    k_work_init_delayable(&probe_work, probe_work_cb);
    k_work_schedule(&probe_work, K_MSEC(CONFIG_IQS9151_PROBE_START_DELAY_MS));
    return 0;
}

SYS_INIT(probe_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);
