/* ATISQUE - Politicas exportadas desde M5-cansat-2027-agent.zip.
 * Fuente: simulaciones/agente/sim/resultados/[politica.csv,
 * semigradiente/politica.csv]
 * NO son Actor-Critico; ambas son politicas greedy derivadas de SARSA.
 * Acciones: 0=avanzar, 1=retroceder, 2=izquierda, 3=derecha.
 * IMPORTANTE: los estados deben codificarse EXACTAMENTE como en
 * sim/cancha_env.py, funcion codificar_estado().
 * No incluye control fisico de motores, seguridad, sensores ni RTOS.
 */
#ifndef ATISQUE_POLITICAS_H
#define ATISQUE_POLITICAS_H
#include <stdint.h>
#define ATISQUE_N_ESTADOS 144u
#define ATISQUE_AVANZAR 0u
#define ATISQUE_RETROCEDER 1u
#define ATISQUE_IZQUIERDA 2u
#define ATISQUE_DERECHA 3u

static const uint8_t ATISQUE_POLITICA_SARSA[ATISQUE_N_ESTADOS] = {
    0, 0, 2, 2, 2, 2, 1, 1, 2, 3, 2, 2, 2, 3, 2, 2, 2, 2,
    0, 0, 0, 2, 3, 0, 3, 2, 3, 0, 3, 3, 3, 3, 0, 0, 0, 1,
    0, 0, 3, 2, 2, 2, 1, 1, 2, 2, 2, 1, 3, 2, 2, 0, 1, 3,
    0, 2, 3, 1, 3, 0, 3, 1, 3, 1, 3, 3, 2, 3, 2, 0, 0, 2,
    2, 3, 2, 3, 2, 3, 2, 1, 3, 3, 2, 2, 1, 3, 2, 2, 1, 1,
    0, 2, 2, 2, 3, 0, 2, 0, 3, 3, 2, 2, 3, 3, 0, 1, 0, 0,
    0, 3, 2, 2, 2, 3, 2, 1, 3, 0, 2, 3, 3, 2, 2, 2, 1, 2,
    0, 0, 2, 2, 3, 3, 3, 2, 3, 0, 3, 3, 3, 2, 0, 1, 0, 0
};

static const uint8_t ATISQUE_POLITICA_SEMIGRADIENTE[ATISQUE_N_ESTADOS] = {
    0, 0, 3, 3, 0, 0, 2, 2, 0, 0, 3, 2, 2, 1, 0, 0, 1, 1,
    0, 0, 3, 3, 0, 0, 3, 3, 3, 3, 0, 0, 3, 3, 1, 1, 1, 1,
    0, 0, 1, 1, 0, 0, 2, 2, 2, 1, 2, 2, 2, 1, 0, 0, 1, 1,
    0, 0, 3, 3, 0, 0, 3, 3, 3, 3, 0, 0, 3, 3, 1, 1, 1, 1,
    0, 0, 1, 1, 2, 1, 2, 2, 2, 1, 2, 2, 2, 1, 0, 2, 1, 1,
    0, 0, 3, 1, 3, 1, 3, 3, 3, 3, 3, 1, 3, 3, 1, 1, 1, 1,
    0, 0, 1, 1, 2, 1, 2, 2, 2, 1, 2, 2, 2, 1, 0, 2, 1, 1,
    0, 0, 3, 1, 3, 1, 3, 3, 3, 3, 0, 1, 3, 3, 1, 1, 1, 1
};
#endif /* ATISQUE_POLITICAS_H */
