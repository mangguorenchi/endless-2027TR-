#ifndef BSP_FLASH_H
#define BSP_FLASH_H

#include <stdbool.h>
#include "remote_store.h"

bool bsp_flash_read(remote_store_record_t *rec);
bool bsp_flash_write(const remote_store_record_t *rec);

#endif /* BSP_FLASH_H */
