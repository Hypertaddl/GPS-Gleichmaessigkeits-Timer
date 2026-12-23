#ifndef FLASH_STORE_H
#define FLASH_STORE_H

 

#include "stm32f3xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

 

#define FLASH_STORE_ADDR   0x0807D000     /* last 12 KB page */
#define FLASH_STORE_MAGIC  0xA55A1234UL
#define FLASH_STORE_VER    1U


/* Put your persistent variables here. Keep the total size a multiple of 4. */

typedef struct {

    uint32_t magic;

    uint32_t version;

    /* ---- user data ---- */

    uint32_t boot_count;

    int32_t  calib_offset;

    float    gain;

    uint8_t  mode;

    uint8_t  reserved[3];

    /* ------------------- */

    uint32_t crc;                 /* must be last */

} Settings_t;

 

bool Settings_Load(Settings_t *s);        /* true = valid data found      */

bool Settings_Save(const Settings_t *s);  /* true = written and verified  */

void Settings_Defaults(Settings_t *s);

 

#endif