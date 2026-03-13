/**
 ******************************************************************************
 * @file    mpu6500.h
 * @brief   MPU-6500 6-axis IMU driver for Jetson Nano (Linux, spidev)
 *
 * Wiring (Jetson Nano J41 40-pin header → MPU-6500):
 *   Pin 23  (SPI1_CLK  / SCLK)  → SCL / SCLK
 *   Pin 21  (SPI1_MISO / MISO)  → AD0 / SDO
 *   Pin 19  (SPI1_MOSI / MOSI)  → SDA / SDI
 *   Pin 24  (SPI1_CS0  / CE0 )  → NCS  (active-low, driven by kernel)
 *   Pin 17  (3.3V)              → VCC
 *   Pin 25  (GND)               → GND
 *
 * Enable SPI on Jetson Nano (run once, then reboot):
 *   sudo /opt/nvidia/jetson-io/jetson-io.py
 *   → "Configure Jetson Nano CSI Connector" → enable SPI1
 *   Device node: /dev/spidev0.0
 *
 * SPI mode : Mode 3 (CPOL=1, CPHA=1), MSB-first
 * Max clock: 20 MHz (datasheet); 8 MHz recommended as a safe default
 *
 * Build:
 *   gcc -O2 -Wall -o imu_demo main_example.c mpu6500.c -lm
 *
 * Run (requires membership of group 'spi' or root):
 *   sudo ./imu_demo            # or: sudo adduser $USER spi && newgrp spi
 ******************************************************************************
 */

#ifndef MPU6500_H
#define MPU6500_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * Register Map  (RM-MPU-6500A-00 Rev 2.1)
 * ========================================================================= */

#define MPU6500_REG_SELF_TEST_X_GYRO    0x00u
#define MPU6500_REG_SELF_TEST_Y_GYRO    0x01u
#define MPU6500_REG_SELF_TEST_Z_GYRO    0x02u
#define MPU6500_REG_SELF_TEST_X_ACCEL   0x0Du
#define MPU6500_REG_SELF_TEST_Y_ACCEL   0x0Eu
#define MPU6500_REG_SELF_TEST_Z_ACCEL   0x0Fu

#define MPU6500_REG_XG_OFFSET_H         0x13u
#define MPU6500_REG_XG_OFFSET_L         0x14u
#define MPU6500_REG_YG_OFFSET_H         0x15u
#define MPU6500_REG_YG_OFFSET_L         0x16u
#define MPU6500_REG_ZG_OFFSET_H         0x17u
#define MPU6500_REG_ZG_OFFSET_L         0x18u

#define MPU6500_REG_SMPLRT_DIV          0x19u
#define MPU6500_REG_CONFIG              0x1Au
#define MPU6500_REG_GYRO_CONFIG         0x1Bu
#define MPU6500_REG_ACCEL_CONFIG        0x1Cu
#define MPU6500_REG_ACCEL_CONFIG2       0x1Du
#define MPU6500_REG_LP_ACCEL_ODR        0x1Eu
#define MPU6500_REG_WOM_THR             0x1Fu

#define MPU6500_REG_FIFO_EN             0x23u
#define MPU6500_REG_I2C_MST_CTRL        0x24u

#define MPU6500_REG_INT_PIN_CFG         0x37u
#define MPU6500_REG_INT_ENABLE          0x38u
#define MPU6500_REG_INT_STATUS          0x3Au

#define MPU6500_REG_ACCEL_XOUT_H        0x3Bu
#define MPU6500_REG_ACCEL_XOUT_L        0x3Cu
#define MPU6500_REG_ACCEL_YOUT_H        0x3Du
#define MPU6500_REG_ACCEL_YOUT_L        0x3Eu
#define MPU6500_REG_ACCEL_ZOUT_H        0x3Fu
#define MPU6500_REG_ACCEL_ZOUT_L        0x40u

#define MPU6500_REG_TEMP_OUT_H          0x41u
#define MPU6500_REG_TEMP_OUT_L          0x42u

#define MPU6500_REG_GYRO_XOUT_H         0x43u
#define MPU6500_REG_GYRO_XOUT_L         0x44u
#define MPU6500_REG_GYRO_YOUT_H         0x45u
#define MPU6500_REG_GYRO_YOUT_L         0x46u
#define MPU6500_REG_GYRO_ZOUT_H         0x47u
#define MPU6500_REG_GYRO_ZOUT_L         0x48u

#define MPU6500_REG_I2C_MST_DELAY_CTRL  0x67u
#define MPU6500_REG_SIGNAL_PATH_RESET   0x68u
#define MPU6500_REG_ACCEL_INTEL_CTRL    0x69u
#define MPU6500_REG_USER_CTRL           0x6Au

#define MPU6500_REG_PWR_MGMT_1          0x6Bu
#define MPU6500_REG_PWR_MGMT_2          0x6Cu

#define MPU6500_REG_FIFO_COUNT_H        0x72u
#define MPU6500_REG_FIFO_COUNT_L        0x73u
#define MPU6500_REG_FIFO_R_W            0x74u
#define MPU6500_REG_WHO_AM_I            0x75u

#define MPU6500_REG_XA_OFFSET_H         0x77u
#define MPU6500_REG_XA_OFFSET_L         0x78u
#define MPU6500_REG_YA_OFFSET_H         0x7Au
#define MPU6500_REG_YA_OFFSET_L         0x7Bu
#define MPU6500_REG_ZA_OFFSET_H         0x7Du
#define MPU6500_REG_ZA_OFFSET_L         0x7Eu

/* =========================================================================
 * Register Bit Definitions
 * ========================================================================= */

/* PWR_MGMT_1 (0x6B) */
#define MPU6500_PWR1_DEVICE_RESET       (1u << 7)
#define MPU6500_PWR1_SLEEP              (1u << 6)
#define MPU6500_PWR1_CYCLE              (1u << 5)
#define MPU6500_PWR1_GYRO_STANDBY       (1u << 4)
#define MPU6500_PWR1_TEMP_DIS           (1u << 3)
#define MPU6500_PWR1_CLKSEL_INTERNAL    0x00u
#define MPU6500_PWR1_CLKSEL_AUTO        0x01u   /**< PLL if ready, else internal */
#define MPU6500_PWR1_CLKSEL_STOP        0x07u

/* PWR_MGMT_2 (0x6C) */
#define MPU6500_PWR2_DIS_XA             (1u << 5)
#define MPU6500_PWR2_DIS_YA             (1u << 4)
#define MPU6500_PWR2_DIS_ZA             (1u << 3)
#define MPU6500_PWR2_DIS_XG             (1u << 2)
#define MPU6500_PWR2_DIS_YG             (1u << 1)
#define MPU6500_PWR2_DIS_ZG             (1u << 0)

/* USER_CTRL (0x6A) */
#define MPU6500_USERCTRL_FIFO_EN        (1u << 6)
#define MPU6500_USERCTRL_I2C_MST_EN     (1u << 5)
#define MPU6500_USERCTRL_I2C_IF_DIS     (1u << 4)   /**< Disable I2C, lock SPI */
#define MPU6500_USERCTRL_FIFO_RST       (1u << 2)
#define MPU6500_USERCTRL_I2C_MST_RST    (1u << 1)
#define MPU6500_USERCTRL_SIG_COND_RST   (1u << 0)

/* SIGNAL_PATH_RESET (0x68) */
#define MPU6500_SIGPATH_GYRO_RST        (1u << 2)
#define MPU6500_SIGPATH_ACCEL_RST       (1u << 1)
#define MPU6500_SIGPATH_TEMP_RST        (1u << 0)

/* INT_PIN_CFG (0x37) */
#define MPU6500_INTCFG_ACTL             (1u << 7)
#define MPU6500_INTCFG_OPEN             (1u << 6)
#define MPU6500_INTCFG_LATCH_INT_EN     (1u << 5)
#define MPU6500_INTCFG_INT_ANYRD_2CLR   (1u << 4)
#define MPU6500_INTCFG_BYPASS_EN        (1u << 1)

/* INT_ENABLE (0x38) */
#define MPU6500_INTEN_WOM_EN            (1u << 6)
#define MPU6500_INTEN_FIFO_OFLOW_EN     (1u << 4)
#define MPU6500_INTEN_RAW_RDY_EN        (1u << 0)

/* INT_STATUS (0x3A) */
#define MPU6500_INTSTAT_WOM_INT         (1u << 6)
#define MPU6500_INTSTAT_FIFO_OFLOW      (1u << 4)
#define MPU6500_INTSTAT_RAW_DATA_RDY    (1u << 0)

/* WHO_AM_I expected value for MPU-6500 */
#define MPU6500_WHO_AM_I_VALUE          0x70u

/* SPI protocol: set bit 7 for read, clear for write */
#define MPU6500_SPI_READ                0x80u
#define MPU6500_SPI_WRITE               0x00u

/* Default SPI clock speed in Hz */
#define MPU6500_SPI_CLOCK_HZ            8000000u

/* =========================================================================
 * Return codes
 * ========================================================================= */

#define MPU6500_OK           0    /**< Success                               */
#define MPU6500_ERR         -1    /**< Generic / syscall error (check errno) */
#define MPU6500_ERR_WHO_AM_I -2   /**< WHO_AM_I mismatch                     */
#define MPU6500_ERR_NULL_PTR -3   /**< NULL pointer argument                 */

/* =========================================================================
 * Enumerations
 * ========================================================================= */

/** @brief Gyroscope full-scale range (GYRO_CONFIG bits [4:3]) */
typedef enum {
    MPU6500_GYRO_FS_250DPS  = 0x00u,  /**< ±250  °/s → 131.0  LSB/°/s */
    MPU6500_GYRO_FS_500DPS  = 0x08u,  /**< ±500  °/s →  65.5  LSB/°/s */
    MPU6500_GYRO_FS_1000DPS = 0x10u,  /**< ±1000 °/s →  32.8  LSB/°/s */
    MPU6500_GYRO_FS_2000DPS = 0x18u,  /**< ±2000 °/s →  16.4  LSB/°/s */
} mpu6500_gyro_fs_t;

/** @brief Accelerometer full-scale range (ACCEL_CONFIG bits [4:3]) */
typedef enum {
    MPU6500_ACCEL_FS_2G  = 0x00u,  /**< ±2g  → 16384 LSB/g */
    MPU6500_ACCEL_FS_4G  = 0x08u,  /**< ±4g  →  8192 LSB/g */
    MPU6500_ACCEL_FS_8G  = 0x10u,  /**< ±8g  →  4096 LSB/g */
    MPU6500_ACCEL_FS_16G = 0x18u,  /**< ±16g →  2048 LSB/g */
} mpu6500_accel_fs_t;

/**
 * @brief Gyroscope / Temperature DLPF (CONFIG bits [2:0])
 *        Active when FCHOICE_B = 0b00 in GYRO_CONFIG
 */
typedef enum {
    MPU6500_DLPF_250HZ = 0x00u,  /**< BW=250 Hz, Fs=8 kHz  */
    MPU6500_DLPF_184HZ = 0x01u,  /**< BW=184 Hz, Fs=1 kHz  */
    MPU6500_DLPF_92HZ  = 0x02u,  /**< BW=92  Hz, Fs=1 kHz  */
    MPU6500_DLPF_41HZ  = 0x03u,  /**< BW=41  Hz, Fs=1 kHz  */
    MPU6500_DLPF_20HZ  = 0x04u,  /**< BW=20  Hz, Fs=1 kHz  */
    MPU6500_DLPF_10HZ  = 0x05u,  /**< BW=10  Hz, Fs=1 kHz  */
    MPU6500_DLPF_5HZ   = 0x06u,  /**< BW=5   Hz, Fs=1 kHz  */
} mpu6500_dlpf_t;

/**
 * @brief Accelerometer DLPF (ACCEL_CONFIG2 bits [2:0])
 *        Active when ACCEL_FCHOICE_B = 0
 */
typedef enum {
    MPU6500_ADLPF_460HZ = 0x00u,
    MPU6500_ADLPF_184HZ = 0x01u,
    MPU6500_ADLPF_92HZ  = 0x02u,
    MPU6500_ADLPF_41HZ  = 0x03u,
    MPU6500_ADLPF_20HZ  = 0x04u,
    MPU6500_ADLPF_10HZ  = 0x05u,
    MPU6500_ADLPF_5HZ   = 0x06u,
} mpu6500_adlpf_t;

/* =========================================================================
 * Configuration & Handle
 * ========================================================================= */

/**
 * @brief  Full driver configuration passed to mpu6500_init().
 */
typedef struct {
    /* --- spidev bus --- */
    const char        *spi_dev;    /**< e.g. "/dev/spidev0.0"              */
    uint32_t           clock_hz;   /**< SPI clock in Hz (0 → use default)  */

    /* --- sensor --- */
    mpu6500_gyro_fs_t  gyro_fs;
    mpu6500_accel_fs_t accel_fs;
    mpu6500_dlpf_t     dlpf;
    mpu6500_adlpf_t    adlpf;
    /**
     * ODR = 1000 Hz / (1 + smplrt_div)  [when DLPF active]
     * 0 → 1 kHz | 1 → 500 Hz | 9 → 100 Hz | 99 → 10 Hz
     */
    uint8_t            smplrt_div;
} mpu6500_config_t;

/**
 * @brief  Internal driver handle – do not modify fields directly.
 */
typedef struct {
    int                spi_fd;      /**< File descriptor for /dev/spidevX.Y */
    mpu6500_config_t   cfg;         /**< Copy of user configuration          */
    float              gyro_scale;  /**< (°/s) per raw LSB                   */
    float              accel_scale; /**< (g)   per raw LSB                   */
} mpu6500_handle_t;

/* =========================================================================
 * Data Structures
 * ========================================================================= */

/** @brief Raw 16-bit ADC counts */
typedef struct {
    int16_t ax, ay, az;
    int16_t gx, gy, gz;
    int16_t temp;
} mpu6500_raw_data_t;

/** @brief Sensor data in physical units */
typedef struct {
    float ax, ay, az;   /**< Acceleration [g]   */
    float gx, gy, gz;   /**< Angular rate [°/s] */
    float temp_c;       /**< Temperature  [°C]  */
} mpu6500_data_t;

/* =========================================================================
 * Public API
 * ========================================================================= */

/**
 * @brief  Open the spidev node, configure it, and initialise the MPU-6500.
 *
 * @param  dev  Caller-allocated, uninitialised handle
 * @param  cfg  Driver configuration
 * @return MPU6500_OK on success, negative error code otherwise
 */
int mpu6500_init(mpu6500_handle_t *dev, const mpu6500_config_t *cfg);

/**
 * @brief  Close the spidev file descriptor.  Call when done.
 */
void mpu6500_deinit(mpu6500_handle_t *dev);

/**
 * @brief  Software-reset the device and re-apply stored configuration.
 * @return MPU6500_OK on success
 */
int mpu6500_reset(mpu6500_handle_t *dev);

/**
 * @brief  Read raw 16-bit values for all axes + temperature.
 * @return MPU6500_OK on success
 */
int mpu6500_read_raw(mpu6500_handle_t *dev, mpu6500_raw_data_t *raw);

/**
 * @brief  Read and convert all sensor data to physical units.
 *         accel [g], gyro [°/s], temp [°C]
 * @return MPU6500_OK on success
 */
int mpu6500_read_data(mpu6500_handle_t *dev, mpu6500_data_t *data);

/**
 * @brief  Read die temperature only [°C].
 *         Formula: T = (TEMP_OUT / 333.87) + 21.0
 */
int mpu6500_read_temperature(mpu6500_handle_t *dev, float *temp_c);

/**
 * @brief  Return true if RAW_DATA_RDY_INT is set in INT_STATUS.
 *         Returns false on SPI read error.
 */
bool mpu6500_data_ready(mpu6500_handle_t *dev);

/** @brief Put device into sleep mode (minimal power draw). */
int mpu6500_sleep(mpu6500_handle_t *dev);

/** @brief Wake device from sleep; waits ~35 ms for sensor settle. */
int mpu6500_wake(mpu6500_handle_t *dev);

/**
 * @brief  Write gyroscope DC-bias offset registers.
 *         Units: raw LSB.  Device subtracts them from readings automatically.
 */
int mpu6500_set_gyro_offset(mpu6500_handle_t *dev,
                             int16_t x_off, int16_t y_off, int16_t z_off);

/**
 * @brief  Write accelerometer offset registers.
 *         15-bit 2's complement, 0.98 mg/LSB, ±16g range regardless of FS.
 *         Reserved bit[0] of each _L register is preserved via read-modify-write.
 */
int mpu6500_set_accel_offset(mpu6500_handle_t *dev,
                              int16_t x_off, int16_t y_off, int16_t z_off);

/* Low-level register access */
int mpu6500_read_reg (mpu6500_handle_t *dev, uint8_t reg, uint8_t *data);
int mpu6500_write_reg(mpu6500_handle_t *dev, uint8_t reg, uint8_t  data);
int mpu6500_read_regs(mpu6500_handle_t *dev, uint8_t reg,
                      uint8_t *buf, uint8_t len);

#ifdef __cplusplus
}
#endif

#endif /* MPU6500_H */
