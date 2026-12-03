#include "Mission_Data.h"
#include "bridge_manager.h"
#include "GPS_Manager.h"
#include "Sensors_Manager.h"
#include "Mission_Manager.h"
#include "usart.h"
#include <string.h>

extern Mission_Data_t cansatData;
extern UART_HandleTypeDef huart1;

// Variables globales con tus nombres exactos
uint8_t gps_byte;
char gps_buffer[100];
uint8_t gps_idx = 0;


/* Diagnostico de recepcion GPS */
volatile uint32_t dbg_gps_rx_bytes = 0u;
volatile uint32_t dbg_gps_rx_posicion = 0u;
volatile uint32_t dbg_gps_init_status = 255u;

/* ============================================
 * BUFFER GPS INDEPENDIENTE PARA NAVEGACION
 * ============================================ */

static char gps_nav_sentence[100] = {0};

static volatile uint32_t gps_nav_tick_ms = 0u;

static volatile uint8_t gps_nav_disponible = 0u;


/* Identificar sentencias NMEA de posicion */
static uint8_t GPS_EsSentenciaPosicion(const char *s)
{
    if (s == NULL || s[0] != '$')
    {
        return 0u;
    }

    return (
        (s[3] == 'G' && s[4] == 'G' && s[5] == 'A') ||
        (s[3] == 'G' && s[4] == 'L' && s[5] == 'L') ||
        (s[3] == 'R' && s[4] == 'M' && s[5] == 'C')
    ) ? 1u : 0u;
}


/* ============================================
 * OBTENER LA ULTIMA SENTENCIA GPS
 * ============================================ */

bool GPS_GetLatestPositionSentence(
    char *destino,
    size_t capacidad,
    uint32_t *edad_ms)
{
    if (destino == NULL ||
        capacidad < sizeof(gps_nav_sentence))
    {
        return false;
    }

    /* Guardar estado actual de interrupciones */
    uint32_t primask = __get_PRIMASK();

    /* Proteger copia contra cambios desde ISR */
    __disable_irq();

    uint8_t disponible = gps_nav_disponible;
    uint32_t timestamp = gps_nav_tick_ms;

    if (disponible)
    {
        memcpy(
            destino,
            gps_nav_sentence,
            sizeof(gps_nav_sentence)
        );
    }

    /* Restaurar estado previo de interrupciones */
    __set_PRIMASK(primask);

    if (!disponible)
    {
        destino[0] = '\0';
        return false;
    }

    destino[capacidad - 1u] = '\0';

    if (edad_ms != NULL)
    {
        *edad_ms = HAL_GetTick() - timestamp;
    }

    return true;
}


void GPS_Init(void)
{
    /* Buffer original */
    gps_idx = 0;

    memset(
        gps_buffer,
        0,
        sizeof(gps_buffer)
    );

    /* Nuevo buffer de navegacion */
    memset(
        gps_nav_sentence,
        0,
        sizeof(gps_nav_sentence)
    );

    gps_nav_tick_ms = 0u;
    gps_nav_disponible = 0u;

    /* Conservar recepcion USART1 por interrupcion */
    HAL_UART_Receive_IT(
        &huart1,
        &gps_byte,
        1
    );
}

/**
 * @brief Rescata la UART si hay ruidos o errores de baudrate.
 * Si el contador se clava en 1, es probable que el micro esté entrando AQUÍ.
 */
/* En GPS_Manager.c */

void HAL_UART_RxCpltCallback(
    UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
    	dbg_gps_rx_bytes++;
        if (gps_byte == '\n')
        {
            if (gps_idx > 5)
            {
                gps_buffer[gps_idx] = '\0';

                /* =================================
                 * COPIA ORIGINAL PARA TELEMETRIA
                 * ================================= */

                strncpy(
                    cansatData.gps_sentence,
                    gps_buffer,
                    sizeof(cansatData.gps_sentence) - 1
                );

                cansatData.gps_sentence[
                    sizeof(cansatData.gps_sentence) - 1
                ] = '\0';


                /* =================================
                 * NUEVA COPIA PARA NAVEGACION
                 * ================================= */

                if (GPS_EsSentenciaPosicion(gps_buffer))
                {
                	dbg_gps_rx_posicion++;
                    memset(
                        gps_nav_sentence,
                        0,
                        sizeof(gps_nav_sentence)
                    );

                    memcpy(
                        gps_nav_sentence,
                        gps_buffer,
                        (size_t)gps_idx + 1u
                    );

                    gps_nav_tick_ms = HAL_GetTick();

                    gps_nav_disponible = 1u;
                }
            }

            gps_idx = 0;
        }
        else if (gps_byte != '\r')
        {
            if (gps_idx < sizeof(gps_buffer) - 1)
            {
                gps_buffer[gps_idx++] = gps_byte;
            }
            else
            {
                gps_idx = 0;
            }
        }

        /* Rearmar recepcion del siguiente caracter */
        HAL_UART_Receive_IT(
            &huart1,
            &gps_byte,
            1
        );
    }
}
