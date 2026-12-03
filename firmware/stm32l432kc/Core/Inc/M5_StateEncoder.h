#ifndef M5_STATE_ENCODER_H
#define M5_STATE_ENCODER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define M5_STATE_N_STATES 144u
#define M5_STATE_UNKNOWN_HEADING 8u

typedef struct {
    double distancia_m;      /* Distancia estimada entre rover y objetivo, en metros */
    double angulo_rel_rad;   /* Direccion objetivo - rumbo del rover, rad (+ izquierda) */
    bool rumbo_conocido;    /* false => sector angular 8 (rumbo desconocido) */
    bool volteado;          /* Carrito invertido */
    bool bloqueado;         /* Bloqueo detectado */
} M5_Observacion_t;

/* Devuelve false si falta la observacion, distancia negativa, NaN o infinito,
 * o angulo no finito cuando rumbo_conocido == true. En error no usa el estado.
 */
bool M5_StateEncoder_Encode(const M5_Observacion_t *obs, uint16_t *estado);

#ifdef __cplusplus
}
#endif

#endif /* M5_STATE_ENCODER_H */
