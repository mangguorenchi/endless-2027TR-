#include "bsp_flash.h"
#include "stm32f1xx_hal.h"
#include "remote_config.h"
#include <string.h>

bool bsp_flash_read(remote_store_record_t *rec)
{
    const volatile uint16_t *src = (const volatile uint16_t *)REMOTE_FLASH_PAGE_ADDR;
    uint16_t dst[sizeof(remote_store_record_t) / 2U];
    uint32_t i;

    if (rec == NULL)
    {
        return false;
    }

    for (i = 0U; i < (sizeof(remote_store_record_t) / 2U); i++)
    {
        dst[i] = src[i];
    }
    memcpy(rec, dst, sizeof(*rec));
    return true;
}

bool bsp_flash_write(const remote_store_record_t *rec)
{
    remote_store_record_t current;
    uint16_t words[sizeof(remote_store_record_t) / 2U];
    FLASH_EraseInitTypeDef erase_cfg;
    uint32_t page_error = 0U;
    uint32_t addr;
    uint32_t i;
    bool ok = true;

    if (rec == NULL)
    {
        return false;
    }

    /* Skip erase/program cycle if stored record already matches */
    if (bsp_flash_read(&current) && memcmp(&current, rec, sizeof(*rec)) == 0)
    {
        return true;
    }

    memcpy(words, rec, sizeof(*rec));

    if (HAL_FLASH_Unlock() != HAL_OK)
    {
        return false;
    }

    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_PGERR | FLASH_FLAG_WRPERR);

    erase_cfg.TypeErase = FLASH_TYPEERASE_PAGES;
    erase_cfg.Banks = FLASH_BANK_1;
    erase_cfg.PageAddress = REMOTE_FLASH_PAGE_ADDR;
    erase_cfg.NbPages = 1U;

    if (HAL_FLASHEx_Erase(&erase_cfg, &page_error) != HAL_OK || page_error != 0xFFFFFFFFUL)
    {
        ok = false;
    }

    addr = REMOTE_FLASH_PAGE_ADDR;
    for (i = 0U; ok && i < (sizeof(remote_store_record_t) / 2U); i++)
    {
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, addr, words[i]) != HAL_OK)
        {
            ok = false;
            break;
        }
        addr += 2U;
    }

    (void)HAL_FLASH_Lock();

    if (!ok)
    {
        return false;
    }

    /* Read-back verification */
    if (!bsp_flash_read(&current))
    {
        return false;
    }
    return (memcmp(&current, rec, sizeof(*rec)) == 0);
}
