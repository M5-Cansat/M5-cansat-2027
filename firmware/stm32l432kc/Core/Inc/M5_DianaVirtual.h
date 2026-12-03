#ifndef M5_DIANA_VIRTUAL_H
#define M5_DIANA_VIRTUAL_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Prueba de banco: objetivo situado 50 m al ESTE de la posicion inicial.
 * Los primeros cinco fixes VALIDOS y NUEVOS forman la referencia inicial.
 * No controla motores ni modifica el estado de la mision.
 */
#define M5_DIANA_DISTANCIA_M   (50.0)
#define M5_DIANA_MUESTRAS_INICIALES (5u)

typedef struct {
    bool fijada;
    uint8_t muestras;
    double suma_latitud;
    double suma_longitud;
    double latitud_inicio;
    double longitud_inicio;
    double latitud_objetivo;
    double longitud_objetivo;
} M5_DianaVirtual_t;

void M5_DianaVirtual_Reset(M5_DianaVirtual_t *diana);

/* Llamar solo con una nueva posicion GPS VALIDADA, con edad <=2500 ms.
 * Durante la captura inicial puede devolver false: aun no hay objetivo.
 * Una vez fijada, devuelve distancia y rumbo geografico (0 Norte, 90 Este).
 */
bool M5_DianaVirtual_Actualizar(M5_DianaVirtual_t *diana,
                               double latitud_deg,
                               double longitud_deg,
                               double *distancia_m,
                               double *rumbo_objetivo_deg);

#ifdef __cplusplus
}
#endif
#endif
