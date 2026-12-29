#include "bsp_adc.h"
#include "adc.h"

static volatile uint16_t s_adc_dma_buf[REMOTE_ADC_OVERSAMPLE][REMOTE_ADC_CH_COUNT];
static volatile uint8_t s_adc_err_flag = 0U;

static void bsp_adc_start_circular(void)
{
    s_adc_err_flag = 0U;
    (void)HAL_ADC_Start_DMA(&hadc1,
                            (uint32_t *)s_adc_dma_buf,
                            (uint32_t)(REMOTE_ADC_OVERSAMPLE * REMOTE_ADC_CH_COUNT));
    if (hadc1.DMA_Handle != NULL)
    {
        /* Circular hardware DMA runs autonomously with 0 Hz CPU interrupt overhead;
         * keep DMA_IT_TE enabled so transfer errors still notify HAL_ADC_ErrorCallback.
         */
        __HAL_DMA_DISABLE_IT(hadc1.DMA_Handle, DMA_IT_HT | DMA_IT_TC);
    }
}

void bsp_adc_init(void)
{
    (void)HAL_ADCEx_Calibration_Start(&hadc1);
    bsp_adc_start_circular();
    /* Wait > 1.34 ms so all 16x4 circular slots hold live readings before first step */
    HAL_Delay(2U);
}

bool bsp_adc_read_window(uint16_t out[REMOTE_ADC_OVERSAMPLE][REMOTE_ADC_CH_COUNT])
{
    uint8_t s;
    uint8_t ch;

    if (out == NULL)
    {
        return false;
    }

    if (s_adc_err_flag != 0U)
    {
        (void)HAL_ADC_Stop_DMA(&hadc1);
        bsp_adc_start_circular();
        return false;
    }

    /* Aligned 16-bit halfword loads are atomic on Cortex-M3 */
    for (s = 0U; s < REMOTE_ADC_OVERSAMPLE; s++)
    {
        for (ch = 0U; ch < REMOTE_ADC_CH_COUNT; ch++)
        {
            out[s][ch] = s_adc_dma_buf[s][ch];
        }
    }
    return true;
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc == &hadc1)
    {
        s_adc_err_flag = 1U;
    }
}
