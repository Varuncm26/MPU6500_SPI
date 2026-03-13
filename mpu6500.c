/**
 ******************************************************************************
 * @file    mpu6500.c
 * @brief   MPU-6500 driver implementation – Jetson Nano / Linux spidev
 *
 * All SPI transfers use the Linux kernel spidev interface via ioctl().
 * Full-duplex SPI_IOC_MESSAGE transfers are used throughout to match the
 * MPU-6500 protocol (simultaneous TX/RX on every byte).
 ******************************************************************************
 */

#include "mpu6500.h"

#include <fcntl.h>          /* open()                   */
#include <unistd.h>         /* close(), usleep()        */
#include <string.h>         /* memset()                 */
#include <errno.h>
#include <stdio.h>          /* perror(), fprintf()      */
#include <math.h>           /* (not strictly needed here, kept for scale) */

#include <sys/ioctl.h>
#include <linux/spi/spidev.h>

/* =========================================================================
 * Private helpers
 * ========================================================================= */

/**
 * @brief  Millisecond delay using usleep().
 */
static inline void delay_ms(unsigned int ms)
{
    usleep((useconds_t)ms * 1000u);
}

/**
 * @brief  Perform a full-duplex SPI transfer of @p len bytes.
 *
 * @param  fd    spidev file descriptor
 * @param  tx    transmit buffer (length @p len)
 * @param  rx    receive  buffer (length @p len); may equal @p tx for in-place
 * @param  len   number of bytes
 * @return 0 on success, -1 on ioctl error
 */
static int spi_transfer(int fd, const uint8_t *tx, uint8_t *rx, uint8_t len)
{
    struct spi_ioc_transfer xfer = {
        .tx_buf        = (unsigned long)tx,
        .rx_buf        = (unsigned long)rx,
        .len           = len,
        .delay_usecs   = 0,
        .speed_hz      = 0,   /* 0 → use the device's configured speed */
        .bits_per_word = 8,
        .cs_change     = 0,
    };

    if (ioctl(fd, SPI_IOC_MESSAGE(1), &xfer) < 0) {
        perror("spi_transfer: SPI_IOC_MESSAGE");
        return -1;
    }
    return 0;
}

/* =========================================================================
 * Low-level register access
 * ========================================================================= */

int mpu6500_write_reg(mpu6500_handle_t *dev, uint8_t reg, uint8_t data)
{
    if (!dev || dev->spi_fd < 0) return MPU6500_ERR_NULL_PTR;

    uint8_t tx[2] = { (uint8_t)(reg & 0x7Fu), data };
    uint8_t rx[2] = { 0, 0 };

    return spi_transfer(dev->spi_fd, tx, rx, 2) == 0 ? MPU6500_OK : MPU6500_ERR;
}

int mpu6500_read_reg(mpu6500_handle_t *dev, uint8_t reg, uint8_t *data)
{
    if (!dev || !data || dev->spi_fd < 0) return MPU6500_ERR_NULL_PTR;

    uint8_t tx[2] = { (uint8_t)(reg | MPU6500_SPI_READ), 0x00u };
    uint8_t rx[2] = { 0, 0 };

    if (spi_transfer(dev->spi_fd, tx, rx, 2) != 0) return MPU6500_ERR;

    *data = rx[1];
    return MPU6500_OK;
}

int mpu6500_read_regs(mpu6500_handle_t *dev, uint8_t reg,
                      uint8_t *buf, uint8_t len)
{
    if (!dev || !buf || dev->spi_fd < 0 || len == 0) return MPU6500_ERR_NULL_PTR;

    /* Build TX: address byte + (len) dummy bytes */
    uint8_t tx[256];
    uint8_t rx[256];

    if ((unsigned)(len + 1) > sizeof(tx)) return MPU6500_ERR;

    memset(tx, 0x00, len + 1u);
    tx[0] = (uint8_t)(reg | MPU6500_SPI_READ);

    if (spi_transfer(dev->spi_fd, tx, rx, (uint8_t)(len + 1u)) != 0)
        return MPU6500_ERR;

    /* Payload starts at rx[1] */
    memcpy(buf, &rx[1], len);
    return MPU6500_OK;
}

/* =========================================================================
 * Initialisation helpers
 * ========================================================================= */

/**
 * @brief  Compute and store gyro / accel scale factors from the config.
 */
static void compute_scale_factors(mpu6500_handle_t *dev)
{
    switch (dev->cfg.gyro_fs) {
        case MPU6500_GYRO_FS_250DPS:  dev->gyro_scale = 1.0f / 131.0f;  break;
        case MPU6500_GYRO_FS_500DPS:  dev->gyro_scale = 1.0f / 65.5f;   break;
        case MPU6500_GYRO_FS_1000DPS: dev->gyro_scale = 1.0f / 32.8f;   break;
        case MPU6500_GYRO_FS_2000DPS: dev->gyro_scale = 1.0f / 16.4f;   break;
        default:                      dev->gyro_scale = 1.0f / 131.0f;  break;
    }
    switch (dev->cfg.accel_fs) {
        case MPU6500_ACCEL_FS_2G:  dev->accel_scale = 1.0f / 16384.0f; break;
        case MPU6500_ACCEL_FS_4G:  dev->accel_scale = 1.0f / 8192.0f;  break;
        case MPU6500_ACCEL_FS_8G:  dev->accel_scale = 1.0f / 4096.0f;  break;
        case MPU6500_ACCEL_FS_16G: dev->accel_scale = 1.0f / 2048.0f;  break;
        default:                   dev->accel_scale = 1.0f / 16384.0f; break;
    }
}

/**
 * @brief  Apply the sensor configuration registers to the device.
 *         Called by both mpu6500_init() and mpu6500_reset().
 */
static int apply_sensor_config(mpu6500_handle_t *dev)
{
    int rc;

    /* 1. Disable I2C interface, force SPI-only */
    rc = mpu6500_write_reg(dev, MPU6500_REG_USER_CTRL,
                            MPU6500_USERCTRL_I2C_IF_DIS);
    if (rc != MPU6500_OK) return rc;

    /* 2. Sample rate divider (only active when DLPF enabled) */
    rc = mpu6500_write_reg(dev, MPU6500_REG_SMPLRT_DIV, dev->cfg.smplrt_div);
    if (rc != MPU6500_OK) return rc;

    /* 3. Gyro DLPF (CONFIG register) */
    rc = mpu6500_write_reg(dev, MPU6500_REG_CONFIG, (uint8_t)dev->cfg.dlpf);
    if (rc != MPU6500_OK) return rc;

    /* 4. Gyro full-scale range (FCHOICE_B = 0b00 → DLPF active) */
    rc = mpu6500_write_reg(dev, MPU6500_REG_GYRO_CONFIG,
                            (uint8_t)dev->cfg.gyro_fs);
    if (rc != MPU6500_OK) return rc;

    /* 5. Accel full-scale range */
    rc = mpu6500_write_reg(dev, MPU6500_REG_ACCEL_CONFIG,
                            (uint8_t)dev->cfg.accel_fs);
    if (rc != MPU6500_OK) return rc;

    /* 6. Accel DLPF (ACCEL_FCHOICE_B = 0 → DLPF active) */
    rc = mpu6500_write_reg(dev, MPU6500_REG_ACCEL_CONFIG2,
                            (uint8_t)dev->cfg.adlpf);
    if (rc != MPU6500_OK) return rc;

    /* 7. INT: clear on any read */
    rc = mpu6500_write_reg(dev, MPU6500_REG_INT_PIN_CFG,
                            MPU6500_INTCFG_INT_ANYRD_2CLR);
    if (rc != MPU6500_OK) return rc;

    /* 8. Enable data-ready interrupt */
    rc = mpu6500_write_reg(dev, MPU6500_REG_INT_ENABLE,
                            MPU6500_INTEN_RAW_RDY_EN);
    if (rc != MPU6500_OK) return rc;

    compute_scale_factors(dev);
    return MPU6500_OK;
}

/* =========================================================================
 * Public API
 * ========================================================================= */

int mpu6500_init(mpu6500_handle_t *dev, const mpu6500_config_t *cfg)
{
    if (!dev || !cfg || !cfg->spi_dev) return MPU6500_ERR_NULL_PTR;

    memset(dev, 0, sizeof(*dev));
    dev->spi_fd = -1;
    dev->cfg    = *cfg;

    /* Use default clock if caller passed 0 */
    if (dev->cfg.clock_hz == 0)
        dev->cfg.clock_hz = MPU6500_SPI_CLOCK_HZ;

    /* --- Open the spidev node --- */
    dev->spi_fd = open(cfg->spi_dev, O_RDWR);
    if (dev->spi_fd < 0) {
        perror("mpu6500_init: open spidev");
        return MPU6500_ERR;
    }

    /* --- Configure spidev --- */
    uint8_t  mode  = SPI_MODE_3;   /* CPOL=1, CPHA=1 */
    uint8_t  bits  = 8;
    uint32_t speed = dev->cfg.clock_hz;

    if (ioctl(dev->spi_fd, SPI_IOC_WR_MODE,          &mode)  < 0 ||
        ioctl(dev->spi_fd, SPI_IOC_WR_BITS_PER_WORD, &bits)  < 0 ||
        ioctl(dev->spi_fd, SPI_IOC_WR_MAX_SPEED_HZ,  &speed) < 0)
    {
        perror("mpu6500_init: spidev config");
        close(dev->spi_fd);
        dev->spi_fd = -1;
        return MPU6500_ERR;
    }

    /* Brief settling delay after power-up / CS idle */
    delay_ms(10);

    /* --- Verify WHO_AM_I --- */
    uint8_t who = 0;
    if (mpu6500_read_reg(dev, MPU6500_REG_WHO_AM_I, &who) != MPU6500_OK) {
        fprintf(stderr, "mpu6500_init: WHO_AM_I read failed\n");
        close(dev->spi_fd);
        dev->spi_fd = -1;
        return MPU6500_ERR;
    }
    if (who != MPU6500_WHO_AM_I_VALUE) {
        fprintf(stderr, "mpu6500_init: WHO_AM_I = 0x%02X, expected 0x%02X\n",
                who, MPU6500_WHO_AM_I_VALUE);
        close(dev->spi_fd);
        dev->spi_fd = -1;
        return MPU6500_ERR_WHO_AM_I;
    }

    /* --- Full device reset --- */
    if (mpu6500_write_reg(dev, MPU6500_REG_PWR_MGMT_1,
                          MPU6500_PWR1_DEVICE_RESET) != MPU6500_OK)
        goto init_fail;
    delay_ms(100);

    /* --- Reset signal paths --- */
    if (mpu6500_write_reg(dev, MPU6500_REG_SIGNAL_PATH_RESET,
                          MPU6500_SIGPATH_GYRO_RST |
                          MPU6500_SIGPATH_ACCEL_RST |
                          MPU6500_SIGPATH_TEMP_RST) != MPU6500_OK)
        goto init_fail;
    delay_ms(100);

    /* --- Wake up, select auto clock source --- */
    if (mpu6500_write_reg(dev, MPU6500_REG_PWR_MGMT_1,
                          MPU6500_PWR1_CLKSEL_AUTO) != MPU6500_OK)
        goto init_fail;
    delay_ms(15);

    /* --- Apply sensor configuration --- */
    if (apply_sensor_config(dev) != MPU6500_OK)
        goto init_fail;

    return MPU6500_OK;

init_fail:
    close(dev->spi_fd);
    dev->spi_fd = -1;
    return MPU6500_ERR;
}

void mpu6500_deinit(mpu6500_handle_t *dev)
{
    if (dev && dev->spi_fd >= 0) {
        close(dev->spi_fd);
        dev->spi_fd = -1;
    }
}

int mpu6500_reset(mpu6500_handle_t *dev)
{
    if (!dev || dev->spi_fd < 0) return MPU6500_ERR_NULL_PTR;

    if (mpu6500_write_reg(dev, MPU6500_REG_PWR_MGMT_1,
                          MPU6500_PWR1_DEVICE_RESET) != MPU6500_OK)
        return MPU6500_ERR;
    delay_ms(100);

    if (mpu6500_write_reg(dev, MPU6500_REG_SIGNAL_PATH_RESET,
                          MPU6500_SIGPATH_GYRO_RST |
                          MPU6500_SIGPATH_ACCEL_RST |
                          MPU6500_SIGPATH_TEMP_RST) != MPU6500_OK)
        return MPU6500_ERR;
    delay_ms(100);

    if (mpu6500_write_reg(dev, MPU6500_REG_PWR_MGMT_1,
                          MPU6500_PWR1_CLKSEL_AUTO) != MPU6500_OK)
        return MPU6500_ERR;
    delay_ms(15);

    return apply_sensor_config(dev);
}

int mpu6500_read_raw(mpu6500_handle_t *dev, mpu6500_raw_data_t *raw)
{
    if (!dev || !raw || dev->spi_fd < 0) return MPU6500_ERR_NULL_PTR;

    /*
     * Burst-read 14 bytes starting at ACCEL_XOUT_H (0x3B):
     *   [0-1]  ACCEL X   [2-3]  ACCEL Y   [4-5]  ACCEL Z
     *   [6-7]  TEMP
     *   [8-9]  GYRO  X   [10-11] GYRO Y   [12-13] GYRO Z
     */
    uint8_t buf[14];
    if (mpu6500_read_regs(dev, MPU6500_REG_ACCEL_XOUT_H, buf, 14) != MPU6500_OK)
        return MPU6500_ERR;

    raw->ax   = (int16_t)((buf[0]  << 8) | buf[1]);
    raw->ay   = (int16_t)((buf[2]  << 8) | buf[3]);
    raw->az   = (int16_t)((buf[4]  << 8) | buf[5]);
    raw->temp = (int16_t)((buf[6]  << 8) | buf[7]);
    raw->gx   = (int16_t)((buf[8]  << 8) | buf[9]);
    raw->gy   = (int16_t)((buf[10] << 8) | buf[11]);
    raw->gz   = (int16_t)((buf[12] << 8) | buf[13]);

    return MPU6500_OK;
}

int mpu6500_read_data(mpu6500_handle_t *dev, mpu6500_data_t *data)
{
    if (!dev || !data || dev->spi_fd < 0) return MPU6500_ERR_NULL_PTR;

    mpu6500_raw_data_t raw;
    int rc = mpu6500_read_raw(dev, &raw);
    if (rc != MPU6500_OK) return rc;

    data->ax = (float)raw.ax * dev->accel_scale;
    data->ay = (float)raw.ay * dev->accel_scale;
    data->az = (float)raw.az * dev->accel_scale;

    data->gx = (float)raw.gx * dev->gyro_scale;
    data->gy = (float)raw.gy * dev->gyro_scale;
    data->gz = (float)raw.gz * dev->gyro_scale;

    /* Datasheet formula: T[°C] = TEMP_OUT / 333.87 + 21.0 */
    data->temp_c = (float)raw.temp / 333.87f + 21.0f;

    return MPU6500_OK;
}

int mpu6500_read_temperature(mpu6500_handle_t *dev, float *temp_c)
{
    if (!dev || !temp_c || dev->spi_fd < 0) return MPU6500_ERR_NULL_PTR;

    uint8_t buf[2];
    if (mpu6500_read_regs(dev, MPU6500_REG_TEMP_OUT_H, buf, 2) != MPU6500_OK)
        return MPU6500_ERR;

    int16_t raw = (int16_t)((buf[0] << 8) | buf[1]);
    *temp_c = (float)raw / 333.87f + 21.0f;
    return MPU6500_OK;
}

bool mpu6500_data_ready(mpu6500_handle_t *dev)
{
    if (!dev || dev->spi_fd < 0) return false;

    uint8_t status = 0;
    if (mpu6500_read_reg(dev, MPU6500_REG_INT_STATUS, &status) != MPU6500_OK)
        return false;

    return (status & MPU6500_INTSTAT_RAW_DATA_RDY) != 0;
}

int mpu6500_sleep(mpu6500_handle_t *dev)
{
    if (!dev || dev->spi_fd < 0) return MPU6500_ERR_NULL_PTR;

    uint8_t pwr1 = 0;
    int rc = mpu6500_read_reg(dev, MPU6500_REG_PWR_MGMT_1, &pwr1);
    if (rc != MPU6500_OK) return rc;

    return mpu6500_write_reg(dev, MPU6500_REG_PWR_MGMT_1,
                              pwr1 | MPU6500_PWR1_SLEEP);
}

int mpu6500_wake(mpu6500_handle_t *dev)
{
    if (!dev || dev->spi_fd < 0) return MPU6500_ERR_NULL_PTR;

    uint8_t pwr1 = 0;
    int rc = mpu6500_read_reg(dev, MPU6500_REG_PWR_MGMT_1, &pwr1);
    if (rc != MPU6500_OK) return rc;

    rc = mpu6500_write_reg(dev, MPU6500_REG_PWR_MGMT_1,
                            pwr1 & (uint8_t)(~MPU6500_PWR1_SLEEP));
    if (rc != MPU6500_OK) return rc;

    delay_ms(35);  /* sensors need time to settle after wake */
    return MPU6500_OK;
}

int mpu6500_set_gyro_offset(mpu6500_handle_t *dev,
                             int16_t x_off, int16_t y_off, int16_t z_off)
{
    if (!dev || dev->spi_fd < 0) return MPU6500_ERR_NULL_PTR;
    int rc;

    rc = mpu6500_write_reg(dev, MPU6500_REG_XG_OFFSET_H,
                            (uint8_t)((x_off >> 8) & 0xFF));
    if (rc) return rc;
    rc = mpu6500_write_reg(dev, MPU6500_REG_XG_OFFSET_L,
                            (uint8_t)(x_off & 0xFF));
    if (rc) return rc;

    rc = mpu6500_write_reg(dev, MPU6500_REG_YG_OFFSET_H,
                            (uint8_t)((y_off >> 8) & 0xFF));
    if (rc) return rc;
    rc = mpu6500_write_reg(dev, MPU6500_REG_YG_OFFSET_L,
                            (uint8_t)(y_off & 0xFF));
    if (rc) return rc;

    rc = mpu6500_write_reg(dev, MPU6500_REG_ZG_OFFSET_H,
                            (uint8_t)((z_off >> 8) & 0xFF));
    if (rc) return rc;
    rc = mpu6500_write_reg(dev, MPU6500_REG_ZG_OFFSET_L,
                            (uint8_t)(z_off & 0xFF));
    return rc;
}

int mpu6500_set_accel_offset(mpu6500_handle_t *dev,
                              int16_t x_off, int16_t y_off, int16_t z_off)
{
    if (!dev || dev->spi_fd < 0) return MPU6500_ERR_NULL_PTR;
    int rc;
    uint8_t lsb_reserved;

    /* X */
    rc = mpu6500_read_reg(dev, MPU6500_REG_XA_OFFSET_L, &lsb_reserved);
    if (rc) return rc;
    rc = mpu6500_write_reg(dev, MPU6500_REG_XA_OFFSET_H,
                            (uint8_t)((x_off >> 7) & 0xFF));
    if (rc) return rc;
    rc = mpu6500_write_reg(dev, MPU6500_REG_XA_OFFSET_L,
                            (uint8_t)((x_off << 1) & 0xFE) |
                            (lsb_reserved & 0x01u));
    if (rc) return rc;

    /* Y */
    rc = mpu6500_read_reg(dev, MPU6500_REG_YA_OFFSET_L, &lsb_reserved);
    if (rc) return rc;
    rc = mpu6500_write_reg(dev, MPU6500_REG_YA_OFFSET_H,
                            (uint8_t)((y_off >> 7) & 0xFF));
    if (rc) return rc;
    rc = mpu6500_write_reg(dev, MPU6500_REG_YA_OFFSET_L,
                            (uint8_t)((y_off << 1) & 0xFE) |
                            (lsb_reserved & 0x01u));
    if (rc) return rc;

    /* Z */
    rc = mpu6500_read_reg(dev, MPU6500_REG_ZA_OFFSET_L, &lsb_reserved);
    if (rc) return rc;
    rc = mpu6500_write_reg(dev, MPU6500_REG_ZA_OFFSET_H,
                            (uint8_t)((z_off >> 7) & 0xFF));
    if (rc) return rc;
    rc = mpu6500_write_reg(dev, MPU6500_REG_ZA_OFFSET_L,
                            (uint8_t)((z_off << 1) & 0xFE) |
                            (lsb_reserved & 0x01u));
    return rc;
}
