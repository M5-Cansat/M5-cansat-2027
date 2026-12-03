#include "M5_DianaVirtual.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define M5_DIANA_PI (3.14159265358979323846)
#define M5_DIANA_RAD (M5_DIANA_PI / 180.0)
#define M5_DIANA_RADIO_TIERRA_M (6378137.0)

void M5_DianaVirtual_Reset(M5_DianaVirtual_t *diana)
{
    if (diana != NULL) {
        memset(diana, 0, sizeof(*diana));
    }
}

bool M5_DianaVirtual_Actualizar(M5_DianaVirtual_t *diana,
                               double latitud_deg,
                               double longitud_deg,
                               double *distancia_m,
                               double *rumbo_objetivo_deg)
{
    if (diana == NULL || distancia_m == NULL || rumbo_objetivo_deg == NULL ||
        !isfinite(latitud_deg) || !isfinite(longitud_deg) ||
        latitud_deg < -90.0 || latitud_deg > 90.0 ||
        longitud_deg < -180.0 || longitud_deg > 180.0) {
        return false;
    }

    if (!diana->fijada) {
        diana->suma_latitud += latitud_deg;
        diana->suma_longitud += longitud_deg;
        if (diana->muestras < M5_DIANA_MUESTRAS_INICIALES) {
            diana->muestras++;
        }
        if (diana->muestras < M5_DIANA_MUESTRAS_INICIALES) {
            return false;
        }

        diana->latitud_inicio =
            diana->suma_latitud / (double)M5_DIANA_MUESTRAS_INICIALES;
        diana->longitud_inicio =
            diana->suma_longitud / (double)M5_DIANA_MUESTRAS_INICIALES;

        double c = cos(diana->latitud_inicio * M5_DIANA_RAD);
        if (fabs(c) < 0.01) { /* No usar aprox. local cerca de polos */
            M5_DianaVirtual_Reset(diana);
            return false;
        }

        const double incremento_lon_deg =
            (M5_DIANA_DISTANCIA_M /
             (M5_DIANA_RADIO_TIERRA_M * c)) / M5_DIANA_RAD;

        if (diana->longitud_inicio + incremento_lon_deg > 180.0) {
            M5_DianaVirtual_Reset(diana); /* evitar cruce del meridiano */
            return false;
        }
        diana->latitud_objetivo = diana->latitud_inicio;
        diana->longitud_objetivo = diana->longitud_inicio + incremento_lon_deg;
        diana->fijada = true;
    }

    /* Proyeccion equirectangular local: adecuada para ~50 m. */
    const double lat_media_rad =
        0.5 * (latitud_deg + diana->latitud_objetivo) * M5_DIANA_RAD;
    const double este_m =
        (diana->longitud_objetivo - longitud_deg) * M5_DIANA_RAD *
        M5_DIANA_RADIO_TIERRA_M * cos(lat_media_rad);
    const double norte_m =
        (diana->latitud_objetivo - latitud_deg) * M5_DIANA_RAD *
        M5_DIANA_RADIO_TIERRA_M;

    *distancia_m = hypot(este_m, norte_m);
    double rumbo = atan2(este_m, norte_m) / M5_DIANA_RAD;
    if (rumbo < 0.0) rumbo += 360.0;
    *rumbo_objetivo_deg = rumbo;
    return isfinite(*distancia_m) && isfinite(*rumbo_objetivo_deg);
}
