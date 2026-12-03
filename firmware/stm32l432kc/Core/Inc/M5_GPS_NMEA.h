#ifndef M5_GPS_NMEA_H
#define M5_GPS_NMEA_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    M5_GPS_NO_DATA = 0,
    M5_GPS_VALID = 1,
    M5_GPS_NO_FIX = 2,
    M5_GPS_BAD_CHECKSUM = 3,
    M5_GPS_UNSUPPORTED = 4,
    M5_GPS_BAD_COORDINATES = 5,
    M5_GPS_BAD_FORMAT = 6,
    M5_GPS_STALE = 7
} M5_GPS_Status_t;

typedef struct {
    double latitude_deg;
    double longitude_deg;
    uint8_t satellites;  /* 0 si la sentencia no aporta ese campo */
} M5_GPS_Fix_t;

/* Solo GGA, GLL y RMC con checksum correcto. No asume que (0,0) es invalido.
   El llamador debe comprobar ademas la antiguedad de la sentencia. */
M5_GPS_Status_t M5_GPS_ParsePosition(const char *sentence, M5_GPS_Fix_t *out);

#ifdef __cplusplus
}
#endif

#endif
