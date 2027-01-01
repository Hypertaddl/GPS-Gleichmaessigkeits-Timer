#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include "gps.h"
#include "main.h"

extern TIM_HandleTypeDef htim15;
extern TIM_HandleTypeDef htim16;
extern TIM_HandleTypeDef htim17;

extern UART_HandleTypeDef huart2;

GPS_t GPS;
uint8_t rx_data = 0;
char rx_buffer_UART[GPSBUFSIZE];
char rx_buffer_PARSE[GPSBUFSIZE];
uint16_t rx_index = 0;

static void GPS_get_field(const char *sentence, int field,
                          char *result, size_t result_size)
{
    if (result_size == 0)
        return;

    result[0] = '\0';

    if (sentence == NULL || field < 1)
        return;

    const char *p = sentence;

    for (int i = 0; i < field; i++)
    {
        p = strchr(p, ',');

        if (p == NULL)
            return;

        p++;
    }

    size_t i = 0;

    while (*p != ',' &&
           *p != '*' &&
           *p != '\r' &&
           *p != '\n' &&
           *p != '\0' &&
           i < result_size - 1)
    {
        result[i++] = *p++;
    }

    result[i] = '\0';
}

static float GPS_get_float(const char *sentence, int field)
{
    char value[20];

    GPS_get_field(sentence, field, value, sizeof(value));

    return strtof(value, NULL);
}

static int GPS_get_int(const char *sentence, int field)
{
    char value[20];

    GPS_get_field(sentence, field, value, sizeof(value));

    return atoi(value);
}

static char GPS_get_char(const char *sentence, int field)
{
    char value[20];

    GPS_get_field(sentence, field, value, sizeof(value));

    return value[0];
}

// ============================================================
// Convert NMEA coordinates to decimal degrees
// ============================================================

float GPS_nmea_to_dec(float deg_coord, char nsew)
{
    int degree = (int)(deg_coord / 100.0f);

    float minutes = deg_coord - degree * 100.0f;

    float decimal = degree + minutes / 60.0f;

    if (nsew == 'S' || nsew == 'W')
    {
        decimal *= -1.0f;
    }

    return decimal;
}

// ============================================================
// Validate NMEA checksum
// ============================================================

static int GPS_valid_checksum(const char *sentence)
{
    if (sentence == NULL || sentence[0] != '$')
        return 0;

    const char *star = strchr(sentence, '*');

    if (star == NULL || strlen(star) != 3)
        return 0;

    char *end;
    unsigned long expected = strtoul(star + 1, &end, 16);

    if (*end != '\0' || end != star + 3 || expected > 255)
        return 0;

    uint8_t checksum = 0;

    for (const char *p = sentence + 1; p < star; p++)
    {
        checksum ^= (uint8_t)*p;
    }

    return checksum == (uint8_t)expected;
}

// ============================================================
// Parse GPS buffer
// ============================================================

void GPS_parse(void)
{
    char sentence[128];
    int index = 0;
    int collecting = 0;

    for (int i = 0; i < GPSBUFSIZE; i++)
    {
        char c = rx_buffer_PARSE[i];

        // Start of a new NMEA sentence
        if (c == '$')
        {
            index = 0;
            sentence[index++] = c;
            collecting = 1;
        }

        // End of NMEA sentence
        else if (c == '\n')
        {
            if (!collecting)
                continue;

            // Remove carriage return
            if (index > 0 && sentence[index - 1] == '\r')
                index--;

            sentence[index] = '\0';

            index = 0;
            collecting = 0;

            // Ignore invalid sentences
            if (!GPS_valid_checksum(sentence))
                continue;

            // --------------------------------------------
            // GGA - Global Positioning System Fix Data
            // --------------------------------------------
            if (!strncmp(sentence, "$GPGGA", 6))
            {
                GPS.utc_time       = GPS_get_float(sentence, 1);
                GPS.nmea_latitude  = GPS_get_float(sentence, 2);
                GPS.ns             = GPS_get_char(sentence, 3);
                GPS.nmea_longitude = GPS_get_float(sentence, 4);
                GPS.ew             = GPS_get_char(sentence, 5);

                GPS.lock           = GPS_get_int(sentence, 6);
                GPS.satelites      = GPS_get_int(sentence, 7);
                GPS.hdop           = GPS_get_float(sentence, 8);

                GPS.msl_altitude   = GPS_get_float(sentence, 9);
                GPS.msl_units      = GPS_get_char(sentence, 10);

                if (GPS.lock > 0 &&
                    (GPS.ns == 'N' || GPS.ns == 'S') &&
                    (GPS.ew == 'E' || GPS.ew == 'W'))
                {
                    GPS.dec_latitude =
                        GPS_nmea_to_dec(GPS.nmea_latitude, GPS.ns);

                    GPS.dec_longitude =
                        GPS_nmea_to_dec(GPS.nmea_longitude, GPS.ew);

                    if (GPS.msl_units == 'M')
                    {
                        GPS.altitude_ft =
                            GPS.msl_altitude * 3.28084f;
                    }
                    else
                    {
                        GPS.altitude_ft = 0.0f;
                    }
                }
                else
                {
                    GPS.dec_latitude = 0.0f;
                    GPS.dec_longitude = 0.0f;
                    GPS.altitude_ft = 0.0f;
                }
            }

            // --------------------------------------------
            // RMC - Recommended Minimum GNSS Data
            // --------------------------------------------
            else if (!strncmp(sentence, "$GPRMC", 6))
            {
                GPS.utc_time   = GPS_get_float(sentence, 1);
                GPS.rmc_status = GPS_get_char(sentence, 2);

                GPS.speed_k    = GPS_get_float(sentence, 7);
                GPS.course_d   = GPS_get_float(sentence, 8);
                GPS.date       = GPS_get_int(sentence, 9);
            }

            // --------------------------------------------
            // GLL - Geographic Position
            // --------------------------------------------
            else if (!strncmp(sentence, "$GPGLL", 6))
            {
                GPS.gll_status = GPS_get_char(sentence, 6);
            }

            // --------------------------------------------
            // VTG - Course Over Ground and Speed
            // --------------------------------------------
            else if (!strncmp(sentence, "$GPVTG", 6))
            {
                GPS.course_t =
                    GPS_get_float(sentence, 1);

                GPS.course_t_unit =
                    GPS_get_char(sentence, 2);

                GPS.course_m =
                    GPS_get_float(sentence, 3);

                GPS.course_m_unit =
                    GPS_get_char(sentence, 4);

                GPS.speed_k =
                    GPS_get_float(sentence, 5);

                GPS.speed_k_unit =
                    GPS_get_char(sentence, 6);

                GPS.speed_km =
                    GPS_get_float(sentence, 7);

                GPS.speed_km_unit =
                    GPS_get_char(sentence, 8);
            }
        }

        // Collect characters
        else if (collecting)
        {
            if (index < (int)sizeof(sentence) - 1)
            {
                sentence[index++] = c;
            }
            else
            {
                // Sentence too long, discard it
                index = 0;
                collecting = 0;
            }
        }
    }
}

// ============================================================
// Calculate Distance between two GPS coordinates using Haversine formula
// ============================================================

double GPS_CalculateDistance(double lat1, double lon1,
                             double lat2, double lon2)
{
    // Convert degrees to radians
    lat1 *= DEG_TO_RAD;
    lon1 *= DEG_TO_RAD;
    lat2 *= DEG_TO_RAD;
    lon2 *= DEG_TO_RAD;

    // Calculate differences
    double dLat = lat2 - lat1;
    double dLon = lon2 - lon1;

    // Haversine formula
    double a = sin(dLat / 2.0) * sin(dLat / 2.0) +
               cos(lat1) * cos(lat2) *
               sin(dLon / 2.0) * sin(dLon / 2.0);

    double c = 2.0 * atan2(sqrt(a), sqrt(1.0 - a));

    return (float)EARTH_RADIUS * c;
}

void ReadGPSData(void)
{
    if (rx_index < GPSBUFSIZE)
    {
        rx_buffer_UART[rx_index++] = rx_data;
    }
    HAL_UART_Receive_IT(&huart2, &rx_data, 1);
}

void CopyGPSData(void)
{
    //GPS Verarbeitung
    memcpy(rx_buffer_PARSE, rx_buffer_UART, GPSBUFSIZE);
    //UART buffer reset
	memset(rx_buffer_UART, 0, sizeof(rx_buffer_UART));
    rx_index = 0;
}