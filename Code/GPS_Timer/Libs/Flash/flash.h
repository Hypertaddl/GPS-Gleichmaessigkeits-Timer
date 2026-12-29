#ifndef FLASH_STORE_H
#define FLASH_STORE_H

#include "stm32f3xx_hal.h"
#include <stdint.h>
#include <stdbool.h>
#include "gps.h"

#define FLASH_STORE_ADDR   0x08064000     /* last 112 KB page */
#define FLASH_STORE_MAGIC  0xA55A1234UL
#define FLASH_STORE_VER    1U


/* Put your persistent variables here. Keep the total size a multiple of 4. */
typedef struct {
    float kursGPSLong;      //GPS Daten für die Rundenlänge in Minuten
    float kursGPSLat;       //GPS Daten für die Rundenlänge in Minuten
    uint32_t kursMeter;     //Distanz in Metern Seit Startpunkt
    uint32_t kursMillisek;  //Millisekunden Dauer des Durchlaufs  
} Kursdaten_t;

typedef struct {
    uint32_t magic;
    uint32_t version;

    /* ---- user data ---- */
    bool timingActive;
    uint8_t durchlauf;

    uint32_t timerMSDurchlauf1;
    uint32_t distanzDurchlauf1;

    uint32_t timerMSDurchlauf2;
    uint32_t distanzDurchlauf2;

    Kursdaten_t kursGPSundMS[MAXRUNLENMIN * SAMPLINGRATE * 60];
    
    /* ------------------- */
    uint32_t crc;                 /* must be last */
} Auswertung_t;

bool Settings_Load(Auswertung_t *s);        /* true = valid data found      */
bool Settings_Save(const Auswertung_t *s);  /* true = written and verified  */
void Settings_Defaults(Auswertung_t *s);

#endif