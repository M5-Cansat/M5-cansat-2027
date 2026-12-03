#include "M5_StateEncoder.h"
#include <math.h>
#include <stddef.h>

#define M5_PI 3.14159265358979323846264338327950288
#define M5_ANG_SECTORES 8u

/* Traduccion de cancha_env.py:codificar_estado(), sin modificar los umbrales. */
bool M5_StateEncoder_Encode(const M5_Observacion_t *obs, uint16_t *estado)
{
    if ((obs == NULL) || (estado == NULL)) {
        return false;
    }
    if (!isfinite(obs->distancia_m) || (obs->distancia_m < 0.0)) {
        return false;
    }

    uint16_t d = 0u;
    if (obs->distancia_m > 5.0)  { d++; }
    if (obs->distancia_m > 15.0) { d++; }
    if (obs->distancia_m > 40.0) { d++; }

    uint16_t a = M5_STATE_UNKNOWN_HEADING;
    if (obs->rumbo_conocido) {
        if (!isfinite(obs->angulo_rel_rad)) {
            return false;
        }
        const double sector = (2.0 * M5_PI) / (double)M5_ANG_SECTORES;
        const double periodo = 2.0 * M5_PI;
        /* Python: (angulo + pi/8) % (2*pi), incluyendo angulos negativos. */
        double desplazado = fmod(obs->angulo_rel_rad + M5_PI / 8.0, periodo);
        if (desplazado < 0.0) {
            desplazado += periodo;
        }
        a = (uint16_t)floor(desplazado / sector) % M5_ANG_SECTORES;
    }

    const uint16_t f = obs->volteado  ? 1u : 0u;
    const uint16_t b = obs->bloqueado ? 1u : 0u;
    *estado = (uint16_t)((((d * 9u) + a) * 2u + f) * 2u + b);
    return (*estado < M5_STATE_N_STATES);
}
