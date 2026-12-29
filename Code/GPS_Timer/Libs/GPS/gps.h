#ifndef GPS_H
#define GPS_H

#define EARTH_RADIUS 6371000.0
#define DEG_TO_RAD (M_PI / 180.0)

#define GPSBUFSIZE  128 * 6 // GPS buffer size
#define MAXRUNLENMIN 10     //Rundenlänge in Minuten
#define SAMPLINGRATE 2       //Abtastrate GPS in Hz

typedef struct{

    // calculated values
    float dec_longitude;
    float dec_latitude;
    float altitude_ft;

    // GGA - Global Positioning System Fixed Data
    float nmea_longitude;
    float nmea_latitude;
    float utc_time;
    char ns, ew;
    int lock;
    int satelites;
    float hdop;
    float msl_altitude;
    char msl_units;

    // RMC - Recommended Minimmum Specific GNS Data
    char rmc_status;
    float speed_k;
    float course_d;
    int date;

    // GLL
    char gll_status;

    // VTG - Course over ground, ground speed
    float course_t; // ground speed true
    char course_t_unit;
    float course_m; // magnetic
    char course_m_unit;
    char speed_k_unit;
    float speed_km; // speek km/hr
    char speed_km_unit;
} GPS_t;

void GPS_parse(void);
void ReadGPSData(void);
void CopyGPSData(void);
double GPS_CalculateDistance(double lat1, double lon1,
                             double lat2, double lon2);
                             
#endif