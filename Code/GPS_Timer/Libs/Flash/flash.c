#include "flash.h"
#include <string.h>

Auswertung_t DD;
Auswertung_t DD2;

static uint32_t crc32_sw(const uint8_t *d, size_t len)
{
    uint32_t crc = 0xFFFFFFFFUL;
    while (len--) {
        crc ^= *d++;
        for (int i = 0; i < 8; i++)
            crc = (crc >> 1) ^ (0xEDB88320UL & (-(int32_t)(crc & 1)));
    }
    return ~crc;
}

static uint32_t settings_crc(const Auswertung_t *s)
{
    return crc32_sw((const uint8_t *)s, offsetof(Auswertung_t, crc));
}

void Settings_Defaults(Auswertung_t *s)
{
    memset(s, 0, sizeof(*s));
    s->magic        = FLASH_STORE_MAGIC;
    s->version      = FLASH_STORE_VER;
}

bool Settings_Load(Auswertung_t *s)
{
    /* Flash is memory-mapped: a plain copy is enough */
    memcpy(s, (const void *)FLASH_STORE_ADDR, sizeof(*s));

    if (s->magic != FLASH_STORE_MAGIC || s->version != FLASH_STORE_VER ||
        s->crc   != settings_crc(s)) {
        Settings_Defaults(s);
        return false;
    }
    return true;
}

bool Settings_Save(const Auswertung_t *in)
{
    Auswertung_t s = *in;                 /* local, aligned copy */
    s.magic   = FLASH_STORE_MAGIC;
    s.version = FLASH_STORE_VER;
    s.crc     = settings_crc(&s);
 
    bool ok = false;
    uint32_t page_err = 0;
 
    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_PGERR | FLASH_FLAG_WRPERR);

    FLASH_EraseInitTypeDef er = {
        .TypeErase   = FLASH_TYPEERASE_PAGES,
        .PageAddress = FLASH_STORE_ADDR,
        .NbPages     = 1
    };

    if (HAL_FLASHEx_Erase(&er, &page_err) == HAL_OK) {
        const uint32_t *src = (const uint32_t *)&s;
        uint32_t addr = FLASH_STORE_ADDR;
        ok = true;
        for (size_t i = 0; i < sizeof(s) / 4; i++) {
            if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, src[i]) != HAL_OK) {
                ok = false;
                break;
            }
            addr += 4;
        }
    }

    HAL_FLASH_Lock();

    /* Verify */
    if (ok && memcmp((const void *)FLASH_STORE_ADDR, &s, sizeof(s)) != 0)
        ok = false;
    return ok;
}