/**
  @file gp2ap04vt_api.h
*/

#ifndef __GP2AP04VT_API_H__
#define __GP2AP04VT_API_H__

#ifdef __KERNEL__ 
#include <linux/types.h>
#include <linux/delay.h>
#include <linux/of_gpio.h>
#include <linux/miscdevice.h>
#endif

#ifndef __KERNEL__ 
#include<stdint.h>
#endif

#define API_REVISION        "gp2ap04vt_api_v104"

// *************************** HARDWARE SETTING ***************************
// #define ARDUINO_UNO
#define STM32 

#ifdef ARDUINO_UNO
#define DELAY_FUNCTION(value) delay(value)
#endif

#ifdef STM32 
extern void HAL_Delay(uint32_t);
#define DELAY_FUNCTION(period) HAL_Delay(period)
#endif

#ifdef __KERNEL__
#define DELAY_FUNCTION(period) mdelay(period)
#endif
// *************************** HARDWARE SETTING ***************************

#define DEVICE_ID                         0x3F

#define MODE_SENSOR_OFF                      0 
#define MODE_RANGING                         1 
#define MODE_OFFSET_CALIBRATION              3 
#define MODE_XTALK_CALIBRATION               4 

#define NO_ACCESS                         0x00
#define ROM                               0x01
#define RAM                               0x02

#define INIT_NO_ERROR                     0x00
#define INIT_ERROR                        0x01

#define NOT_CALIBRATED                    0x00
#define USER_OFFSET_CALIBRATION_DONE      0x01
#define USER_XTALK_CALIBRATION_DONE       0x02
#define USER_CALIBRATION_DONE             0x03
#define USER_OFFSET_CALIBRATION_FAILED    0xFF 
#define USER_XTALK_CALIBRATION_FAILED     0xFE 

#define OP_SHUTDOWN                       0x00
#define OP_RUN                            0x80
#define OP_ONCE                           0x00
#define OP_CONTINUOUS                     0x40

#define SENSOR_ON                            1
#define SENSOR_OFF                           0

#define DYNAMIC_ADDRESS_SETTING_MODE         1
#define NORMAL_MODE                          0

#define INT_DISENABLE                     0x00
#define INT_ENABLE                        0x20
#define PIN_PROX                          0x00
#define PIN_MEASUREMENT_END               0x04
#define PIN_ERROR                         0x08
#define PIN_WINDOW                        0x0C
#define PIN_NO_ERROR_MEASUREMENT_END      0x10
#define INTTYPE_LEVEL                     0x00
#define INTTYPE_PULSE                     0x02
#define SET_CONV1_100HZ                     13
#define SET_CONV1_60HZ                      25
#define SET_CONV1_60HZ_LP                   13 
#define SET_CONV1_30HZ                      57
#define SET_CONV1_30HZ_LP                   13 
#define SET_INTERVAL_100HZ                   0
#define SET_INTERVAL_60HZ                    3
#define SET_INTERVAL_60HZ_LP                15 
#define SET_INTERVAL_30HZ                   10
#define SET_INTERVAL_30HZ_LP                54 
#define VCSEL_30MA                        0x0A

// *************************** USER SETTING ***************************
#define SET_VCSEL              VCSEL_30MA 
#define SET_CONV1              SET_CONV1_100HZ
#define SET_INTERVAL           SET_INTERVAL_100HZ
#define SET_INTERRUPT          PIN_MEASUREMENT_END | INT_ENABLE | INTTYPE_LEVEL

#define SET_TH_PROX                         30 // mm
#define SET_TH_RANGE_L                      20 // mm
#define SET_TH_RANGE_H                     100 // mm
#define SET_TH_HYS                           5 // mm

// Note: The SET_CALIBRATION_NUMBER value must be set to 100 or higher.
#define SET_CALIBRATION_NUMBER             100 // times 
#define OFFSET_CALIBRAION_DISTANCE_MM       20 // mm
// *************************** USER SETTING ***************************

#define SET_SPAD_SL                       0x07
#define SET_DIS_SPAD_AUTO                 0x00
#define SET_TH_XTALK_AMB                   500
#define SET_MAXCOUNT_XTALK                 300
#define SET_TH_HXTALK                      250
#define SET_TH_LOWSIG                     2000
#define SET_TH_LOWSN                        40
#define SET_TH_HAMB                       4095
#define SET_TH_HSIG         (uint32_t)0xFFFFFF
#define SET_TH_CONFI_LV                      0
#define SET_PARAM_CONFI1                   400
#define SET_PARAM_CONFI2                  1280
#define SET_TH_SQ_3SIGMA                    25
#define SET_EN_RAWRANGE                      0

/**
 * @brief gp2ap04vt data structure.
 */
struct gp2ap04vt_data {
    uint8_t  mode; //!< Off, ranging, offset_calibration, crosstalk calibration
    uint8_t  sensor_status; //!< Sensor calibration status

    // Range results
    uint8_t  int_status;//!< Interrupt status
    int16_t  range; //!< Range [0.1mm]
    uint16_t range_status; //!< Range error status
    uint8_t  confidence; //!< Unused confidence level
    uint16_t xtalk; //!< Automatically updated crosstalk data 

    // Signal
    int32_t  signal; //!< Return signal
    int32_t  amb; //!< Return ambient signal
    int32_t  signal_ref; //!< Reference signal
    int32_t  amb_ref; //!< Reference ambient signal
    uint32_t vs1; //!< Internal spad calibration data

    // User calibration
    int32_t  offset_0p1mm; //!< Offset calibration data [0.1mm]
    int32_t  offset_user; //!< Offset calibration data [0.01bin]
    uint32_t xtalk_user; //!< Crosstalk calibration data [counts]
};

/**
 * @brief gp2ap04vt sensor structure.
 */
struct gp2ap04vt_sensor {
    uint8_t target_addr; //!< I2C target(static) address: 0x29

#ifdef __KERNEL__
    struct mutex mutex; //!< Mutex
    struct i2c_client *client; //!< I2c client
    struct miscdevice gp2ap04vt_misc; //!< Misc device
    struct input_dev *range_input_dev; //!< Input device
    struct delayed_work work_queue_timer; //!< Delay work queue 
    struct work_struct work_queue_ext_int; //!< Wrok queue
    uint8_t range_enabled; //!< range enable status
    int range_delay; //!< work queue dealy value
    int range_irq; //!< irq number
    
    int gp2ap04vt_opened; //!< misc device status

    enum of_gpio_flags irq_gpio_flags; //!< irq flag

#endif

    struct gp2ap04vt_data data; //!< gp2ap04vt data structure
};

#ifdef __KERNEL__ 
extern int gp2ap_i2c_write(struct gp2ap04vt_sensor *, uint8_t, uint8_t *, uint8_t);
extern int gp2ap_i2c_read(struct gp2ap04vt_sensor *, uint8_t, uint8_t *, uint8_t);
#endif

#ifndef __KERNEL__ 
void gp2ap_i2c_write(struct gp2ap04vt_sensor *, uint8_t, uint8_t *, uint8_t);
void gp2ap_i2c_read(struct gp2ap04vt_sensor *, uint8_t, uint8_t *, uint8_t);
#endif

/**
 * @brief Initialize parameters.
 * @param *pdev GP2AP04VT sensor structure pointer. 
 */
void gp2ap04vt_init_paramas(struct gp2ap04vt_sensor *pdev);

/**
 * @brief Set register setting.
 * @param *pdev GP2AP04VT sensor structure pointer. 
 */
void gp2ap04vt_init_sensor(struct gp2ap04vt_sensor *pdev);

/**
 * @brief Clear calibration data. The sensor's register value is initialized.
 * @param *pdev GP2AP04VT sensor structure pointer. 
 */
void gp2ap04vt_clear_calibration_data(struct gp2ap04vt_sensor *pdev);

/**
 * @brief Set internal elements calibration data 
 * @param *pdev GP2AP04VT sensor structure pointer. 
 */
void gp2ap04vt_set_vs1(struct gp2ap04vt_sensor *pdev);

/**
 * @brief Reset all registers.
 * @param *pdev GP2AP04VT sensor structure pointer. 
 */
void gp2ap04vt_software_reset(struct gp2ap04vt_sensor *pdev);

/**
 * @brief  Enable/disable gp2ap04vt sensor.
 * @param *pdev GP2AP04VT sensor structure pointer. 
 * @param enable 0: disable, 1: enable
 */
void gp2ap04vt_enable_sensor(struct gp2ap04vt_sensor *pdev, uint8_t enable);

/**
 * @brief Start gp2ap04vt sensor.
 * @param *pdev GP2AP04VT sensor structure pointer. 
 */
void gp2ap04vt_start_ranging(struct gp2ap04vt_sensor *pdev);

/**
 * @brief Stop gp2ap04vt sensor.
 * @param *pdev GP2AP04VT sensor structure pointer. 
 */
void gp2ap04vt_stop_ranging(struct gp2ap04vt_sensor *pdev);

/**
 * @brief Read the measurement range data.
 * @param *pdev GP2AP04VT data structure pointer. 
 */
void gp2ap04vt_read_range_data(struct gp2ap04vt_sensor *pdev);

/**
   @brief Check status data(0x28, 0x2B, 0x2C)
 * @param *pdev GP2AP04VT data structure pointer. 
 */
void gp2ap04vt_read_status_data(struct gp2ap04vt_sensor *pdev);

/**
 * @brief Read firmware checksum data.
 * @param *pdev GP2AP04VT sensor structure pointer. 
 * @return fw checksum.
 */
uint16_t gp2ap04vt_read_checksum(struct gp2ap04vt_sensor *pdev);

/**
 * @brief Get fw version.
 * @param *pdev GP2AP04VT sensor structure pointer. 
 * @return fw version. 
 */
uint8_t gp2ap04vt_get_fw_version(struct gp2ap04vt_sensor *pdev);

/**
 * @brief Get device id.
 * @param *pdev GP2AP04VT sensor structure pointer. 
 * @return Gp2ap04vt device id.
 */
uint8_t gp2ap04vt_get_device_id(struct gp2ap04vt_sensor *pdev);

/**
   @brief Get the measurement range, status, xtalk data.
 * @param *pdev GP2AP04VT sensor structure pointer. 
 */
void gp2ap04vt_get_range_data(struct gp2ap04vt_sensor *pdev);

/**
 * @brief Get signal data [count].
 * @param *pdev GP2AP04VT sensor structure pointer. 
 */
void gp2ap04vt_get_signal_data(struct gp2ap04vt_sensor *pdev);

/**
 * @brief Read the FLAG register at register address 0x28. 
 * @param *pdev GP2AP04VT sensor structure pointer. 
 * @return The flag data. 
 */
uint8_t gp2ap04vt_read_flag(struct gp2ap04vt_sensor *pdev);

/**
 * @brief Clear the FLAG register at register address 0x28. 
 * @param *pdev GP2AP04VT sensor structure pointer. 
 */
void gp2ap04vt_clear_flag(struct gp2ap04vt_sensor *pdev);

/**
 * @brief Perform offset calibration.
 * @param *pdev GP2AP04VT sensor structure pointer. 
 */
void gp2ap04vt_perform_offset_calibration(struct gp2ap04vt_sensor *pdev);

/**
 * @brief Perform crosstalk calibration.
 * @param *pdev GP2AP04VT sensor structure pointer. 
 */
void gp2ap04vt_perform_xtalk_calibration(struct gp2ap04vt_sensor *pdev);

/**
 * @brief Get offset calibration data.
 * @param *pdev GP2AP04VT sensor structure pointer. 
 */
void gp2ap04vt_get_offset_data(struct gp2ap04vt_sensor *pdev);

/**
 * @brief Get crosstalk calibration data.
 * @param *pdev GP2AP04VT sensor structure pointer. 
 */
void gp2ap04vt_get_xtalk_data(struct gp2ap04vt_sensor *pdev);

/**
 * @brief Set offset data to gp2ap04vt sensor.
 * @param *pdev GP2AP04VT sensor structure pointer. 
 */
void gp2ap04vt_set_offset_data(struct gp2ap04vt_sensor *pdev);

/**
 * @brief Set crosstalk data to gp2ap04vt sensor.
 * @param *pdev GP2AP04VT sensor structure pointer. 
 */
void gp2ap04vt_set_xtalk_data(struct gp2ap04vt_sensor *pdev);

/**
 * @brief Read internal elements calibration data.
 * @param *pdev GP2AP04VT sensor structure pointer. 
 */
void gp2ap04vt_read_internal_calibration(struct gp2ap04vt_sensor *pdev);

/**
 * @brief Multi-target address setting by controlling VDD of each sensor.
 * @param *pdev GP2AP04VT sensor structure pointer. 
 * @param dynamic_addr Dynamic address. 
 */
void gp2ap04vt_set_multiple_sensors(struct gp2ap04vt_sensor *pdev, uint8_t dynamic_addr);

/**
 * @brief Multi-target address setting by communication eanbel method.
 * @param *pdev GP2AP04VT sensor structure pointer. 
   @param mode communication mode or normal mode 
 */
void gp2ap04vt_set_multiple_sensors_ce(struct gp2ap04vt_sensor *pdev, uint8_t mode);

/**
 * @brief Multi-target address setting by daisy chain method.
 * @param *pdev GP2AP04VT sensor structure pointer. 
   @param mode daisy chain mode or normal mode 
 */
void gp2ap04vt_set_multiple_sensors_dc(struct gp2ap04vt_sensor *pdev, uint8_t);

/**
 * @brief Setting the output terminal GPIO1 in daisy chain mode.
 * @param *pdev GP2AP04VT sensor structure pointer. 
 * @param ouput 0: low level, 1: high level. 
 */
void gp2ap04vt_set_gpio1(struct gp2ap04vt_sensor *pdev, uint8_t output);

/**
 * @brief Set dynamic addresses when using multiple sensors.
 * @param *pdev GP2AP04VT sensor structure pointer. 
 * @param dynamic_addr Dynamic address. 
 */
void gp2ap04vt_set_dynamic_address(struct gp2ap04vt_sensor *pdev, uint8_t dynamic_addr);

#endif //__GP2AP04VT_API_H__
