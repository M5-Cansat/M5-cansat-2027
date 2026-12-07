
#include "Motor_Manager.h"
#include "main.h"
#include "M5_politicas_entrenadas.h"

/*
 * ATISQUE - Control del rover mediante L298N
 *
 * Motor izquierdo (A):
 *   IN1 = PA4
 *   IN2 = PA12
 *
 * Motor derecho (B):
 *   IN3 = PB5
 *   IN4 = PA8
 *
 * ENA y ENB:
 *   Jumpers habilitados durante las pruebas.
 *
 * Las acciones corresponden a la politica
 * SARSA entrenada:
 *
 * 0 = Avanzar
 * 1 = Retroceder
 * 2 = Girar izquierda
 * 3 = Girar derecha
 */

volatile uint8_t dbg_motor_accion = 255u;

/* ==========================================
 * CONTROL DE LAS CUATRO ENTRADAS DEL L298N
 * ========================================== */

static void Motor_SetPins(
    GPIO_PinState in1,
    GPIO_PinState in2,
    GPIO_PinState in3,
    GPIO_PinState in4)
{
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, in1);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_12, in2);

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, in3);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, in4);
}

/* ==========================================
 * INICIALIZACION DEL CONTROL DE MOTORES
 * ========================================== */

void Motor_Manager_Init(void)
{
    Motor_Manager_Stop();
}

/* ==========================================
 * DETENER AMBOS MOTORES
 * ========================================== */

void Motor_Manager_Stop(void)
{
    Motor_SetPins(
        GPIO_PIN_RESET,
        GPIO_PIN_RESET,
        GPIO_PIN_RESET,
        GPIO_PIN_RESET
    );

    dbg_motor_accion = 255u;
}

/* ==========================================
 * EJECUTAR ACCION DE LA POLITICA SARSA
 * ========================================== */

void Motor_Manager_Execute(uint8_t accion)
{
    /* Estado neutro previo a cada maniobra */
    Motor_SetPins(
        GPIO_PIN_RESET,
        GPIO_PIN_RESET,
        GPIO_PIN_RESET,
        GPIO_PIN_RESET
    );

    switch (accion)
    {
        /* ACCION 0: AVANZAR */
        case ATISQUE_AVANZAR:

            Motor_SetPins(
                GPIO_PIN_SET,
                GPIO_PIN_RESET,
                GPIO_PIN_SET,
                GPIO_PIN_RESET
            );

            break;

        /* ACCION 1: RETROCEDER */
        case ATISQUE_RETROCEDER:

            Motor_SetPins(
                GPIO_PIN_RESET,
                GPIO_PIN_SET,
                GPIO_PIN_RESET,
                GPIO_PIN_SET
            );

            break;

        /* ACCION 2: GIRAR IZQUIERDA */
        case ATISQUE_IZQUIERDA:

            /* Motor izquierdo detenido */
            /* Motor derecho avanzando */

            Motor_SetPins(
                GPIO_PIN_RESET,
                GPIO_PIN_RESET,
                GPIO_PIN_SET,
                GPIO_PIN_RESET
            );

            break;

        /* ACCION 3: GIRAR DERECHA */
        case ATISQUE_DERECHA:

            /* Motor izquierdo avanzando */
            /* Motor derecho detenido */

            Motor_SetPins(
                GPIO_PIN_SET,
                GPIO_PIN_RESET,
                GPIO_PIN_RESET,
                GPIO_PIN_RESET
            );

            break;

        /* ACCION NO VALIDA */
        default:

            Motor_Manager_Stop();
            return;
    }

    dbg_motor_accion = accion;
}
