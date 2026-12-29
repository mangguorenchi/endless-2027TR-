#ifndef REMOTE_CONFIG_H
#define REMOTE_CONFIG_H

#include <stdint.h>

/* ADC scan and oversampling geometry */
#define REMOTE_ADC_CH_COUNT          4U
#define REMOTE_ADC_OVERSAMPLE        16U
#define REMOTE_ADC_TRIM_COUNT        4U   /* Drop 4 lowest and 4 highest out of 16 */
#define REMOTE_ADC_MAX_VALUE         4095U
#define REMOTE_ADC_SPIKE_SPREAD_TH   120U /* Diagnostic counter threshold */

/* Logical joystick axes */
#define REMOTE_AXIS_LX               0U
#define REMOTE_AXIS_LY               1U
#define REMOTE_AXIS_RX               2U
#define REMOTE_AXIS_RY               3U
#define REMOTE_AXIS_COUNT            4U

/* 0-based index into ADC1 4-channel scan sequence (Rank 1..4 -> 0..3):
 * Rank1=IN9(PB1)->RX, Rank2=IN7(PA7)->LX, Rank3=IN6(PA6)->LY, Rank4=IN8(PB0)->RY
 */
#define REMOTE_AXIS_LX_ADC_IDX       1U
#define REMOTE_AXIS_LY_ADC_IDX       2U
#define REMOTE_AXIS_RX_ADC_IDX       0U
#define REMOTE_AXIS_RY_ADC_IDX       3U

#define REMOTE_AXIS_LX_INVERT        0U
#define REMOTE_AXIS_LY_INVERT        0U
#define REMOTE_AXIS_RX_INVERT        1U
#define REMOTE_AXIS_RY_INVERT        1U

/* Fallback calibration measured on the self-made stick (0.02V..0.45V at ADC pin) */
#define REMOTE_JOY_DEFAULT_MIN       25U
#define REMOTE_JOY_DEFAULT_MID       290U
#define REMOTE_JOY_DEFAULT_MAX       556U
#define REMOTE_JOY_MIN_HALF_SPAN     20U  /* Guards divide-by-zero and bad cal */
#define REMOTE_JOY_DEADZONE          12U  /* Smooth linear remap outside +-12 counts */

#define REMOTE_JOY_NEUTRAL_X100      5000U
#define REMOTE_JOY_MAX_X100          10000U

/* Wireless and screen protocol constants */
#define REMOTE_WIRELESS_FRAME_LEN    18U
#define REMOTE_SCREEN_RX_FRAME_LEN   10U
#define REMOTE_SCREEN_RX_TIMEOUT_MS  50U
#define REMOTE_TJC_TX_BUF_SIZE       192U
#define REMOTE_EVENT_QUEUE_CAP       8U

/* High-priority emergency stop button (matches dm_demo REMOTE_ESTOP_BUTTON) */
#define REMOTE_BTN_ESTOP             0x0EU
#define REMOTE_ESTOP_BURST_FRAMES    5U

/* Boot defaults */
#define REMOTE_DEFAULT_SPEED_PCT     50U
#define REMOTE_DEFAULT_LIFT_PCT      50U
#define REMOTE_DEFAULT_ID            1U
#define REMOTE_DEFAULT_HABITS        0U

/* Screen page IDs */
#define REMOTE_PAGE_MAIN             1U
#define REMOTE_PAGE_CALIBRATION      2U
#define REMOTE_PAGE_DEBUG            99U

/* Cooperative scheduler periods (ms) */
#define REMOTE_JOY_PERIOD_MS         5U
#define REMOTE_TX_PERIOD_MS          20U
#define REMOTE_HMI_PERIOD_MS         50U
#define REMOTE_HMI_KEEPALIVE_MS      200U
#define REMOTE_LED_NORMAL_PERIOD_MS  500U
#define REMOTE_LED_CAL_PERIOD_MS     125U

/* Flash storage configuration (STM32F103C8T6 64KB Flash, 1KB page size) */
#define REMOTE_FLASH_PAGE_ADDR       0x0800E000UL
#define REMOTE_FLASH_MAGIC           0x524D5432UL /* "RMT2" */
#define REMOTE_FLASH_VERSION         1U

#endif /* REMOTE_CONFIG_H */
