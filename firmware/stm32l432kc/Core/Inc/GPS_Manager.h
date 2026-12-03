
#ifndef INC_GPS_MANAGER_H_
#define INC_GPS_MANAGER_H_

#include "main.h"
#include "Mission_Data.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Inicializacion GPS existente */
void GPS_Init(void);

/* Declaracion original */
void GPS_ProcessChar(uint8_t rx_data);

/*
 * Obtiene una copia de la ultima sentencia NMEA
 * de posicion recibida por USART1.
 *
 * destino: buffer donde se copiara la sentencia
 * capacidad: tamaño del buffer (minimo 100 bytes)
 * edad_ms: tiempo transcurrido desde la recepcion
 *
 * Retorna true si existe una sentencia disponible.
 *
 * Debe llamarse desde una tarea, no desde una ISR.
 */
bool GPS_GetLatestPositionSentence(
    char *destino,
    size_t capacidad,
    uint32_t *edad_ms
);

#endif
