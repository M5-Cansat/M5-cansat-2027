/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * File Name          : freertos.c
 * Description        : Code for freertos applications
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/

/* USER CODE BEGIN Includes */

#include "M5_GPS_NMEA.h"
#include "M5_StateEncoder.h"
#include "M5_DianaVirtual.h"
#include "M5_politicas_entrenadas.h"

#include "Mission_Data.h"
#include "Bridge_Manager.h"
#include "GPS_Manager.h"
#include "Sensors_Manager.h"
#include "Mission_Manager.h"
#include "ekf_orientation.h"

#include <string.h>

/* USER CODE END Includes */


/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* Diagnostico de diana virtual */
volatile uint8_t dbg_diana_fijada = 0u;
volatile uint8_t dbg_diana_muestras = 0u;

volatile double dbg_diana_latitud = 0.0;
volatile double dbg_diana_longitud = 0.0;

volatile double dbg_diana_distancia_m = -1.0;
volatile double dbg_diana_rumbo_objetivo_deg = 0.0;

volatile uint16_t dbg_diana_estado_politica =
    ATISQUE_N_ESTADOS;

volatile uint8_t dbg_diana_accion_politica = 255u;

/* Rumbo simulado para una prueba posterior */
volatile uint8_t dbg_rumbo_simulado_activo = 0u;
volatile double dbg_rumbo_simulado_deg = 0.0;
volatile uint32_t dbg_parser_completadas = 0u;
volatile uint32_t dbg_heap_libre = 0u;
extern Mission_Data_t cansatData; // Definición de la instancia global
/* Diagnostico GPS periodico */

volatile uint32_t dbg_gps_nuevas_procesadas = 0u;
volatile uint32_t dbg_gps_fixes_validos = 0u;
volatile uint32_t dbg_gps_sentencias_repetidas = 0u;
volatile uint32_t dbg_gps_sentencias_antiguas = 0u;

/* Ultima posicion aceptada por el parser */
volatile M5_GPS_Fix_t dbg_gps_ultima_posicion_valida;
/* Diagnostico de ejecucion del parser NMEA */
volatile uint8_t dbg_parser_etapa = 0u;
volatile uint8_t dbg_parser_resultado = 255u;

volatile uint32_t dbg_parser_llamadas = 0u;

volatile uint32_t dbg_parser_pila_antes = 0u;
volatile uint32_t dbg_parser_pila_despues = 0u;

/* Diagnostico de copia de sentencias GPS */
volatile uint32_t dbg_gps_copias_ok = 0u;
volatile uint32_t dbg_gps_copias_fallidas = 0u;
volatile uint32_t dbg_gps_copia_edad_ms = 0xFFFFFFFFu;
volatile uint8_t dbg_gps_primer_caracter = 0u;


/* ============================================
 * VARIABLES DE DEPURACION DEL AGENTE SARSA
 * ============================================ */

volatile uint16_t dbg_nav_estado = 2u;

volatile uint8_t dbg_nav_accion = 255u;

volatile uint32_t dbg_nav_ciclos = 0u;

volatile uint8_t dbg_nav_creada = 0u;

/* ============================================
 * VARIABLES DE DIAGNOSTICO GPS
 * ============================================ */

volatile uint8_t dbg_gps_estado = M5_GPS_NO_DATA;

volatile uint32_t dbg_gps_edad_ms = 0xFFFFFFFFu;

volatile double dbg_gps_latitud = 0.0;

volatile double dbg_gps_longitud = 0.0;

volatile uint8_t dbg_gps_satelites = 0u;


/* Diagnostico de pila disponible por tarea */
volatile uint32_t dbg_pila_nav_bytes = 0u;
volatile uint32_t dbg_pila_bridge_bytes = 0u;
volatile uint32_t dbg_pila_sensors_bytes = 0u;
volatile uint32_t dbg_pila_mission_bytes = 0u;

/* Validacion completa de la politica entrenada */
volatile uint32_t dbg_nav_hash = 0u;

volatile uint16_t dbg_nav_estados_verificados = 0u;

volatile uint16_t dbg_nav_acciones_invalidas = 0u;

/*
 * 0 = Sin verificar
 * 1 = Politica validada
 * 2 = Error de validacion
 */
volatile uint8_t dbg_nav_validacion = 0u;

/* Identificador de la tarea */
osThreadId_t NavTaskHandle;

/* Configuracion de NavTask */
const osThreadAttr_t NavTask_attributes = {
    .name = "NavTask",
    .stack_size = 1536,
    .priority = (osPriority_t) osPriorityNormal,
};


/* USER CODE END Variables */
/* Definitions for MissionTask */
osThreadId_t MissionTaskHandle;
const osThreadAttr_t MissionTask_attributes = {
  .name = "MissionTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for SensorsTask */
osThreadId_t SensorsTaskHandle;
const osThreadAttr_t SensorsTask_attributes = {
  .name = "SensorsTask",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for BridgeTask */
osThreadId_t BridgeTaskHandle;
const osThreadAttr_t BridgeTask_attributes = {
  .name = "BridgeTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
void StartNavTask(void *argument);
/* USER CODE END FunctionPrototypes */

void StartMissionTask(void *argument);
void StartTaskSensorsTask(void *argument);
void StartTaskBridgeTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */
	Sensors_Init(); // Inicializa MPU9250 y BMP280 // Configura el estado inicial y el PWM a los 200m
  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
	/* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
	/* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
	/* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
	/* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of MissionTask */
  MissionTaskHandle = osThreadNew(StartMissionTask, NULL, &MissionTask_attributes);

  /* creation of SensorsTask */
  SensorsTaskHandle = osThreadNew(StartTaskSensorsTask, NULL, &SensorsTask_attributes);

  /* creation of BridgeTask */
  BridgeTaskHandle = osThreadNew(StartTaskBridgeTask, NULL, &BridgeTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */

	/* Crear tarea del agente entrenado */
	NavTaskHandle = osThreadNew(
	    StartNavTask,
	    NULL,
	    &NavTask_attributes
	);

	/* Verificar que la tarea se creo */
	dbg_nav_creada =
	    (NavTaskHandle != NULL) ? 1u : 0u;

  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
	/* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartMissionTask */
/**
 * @brief  Function implementing the MissionTask thread.
 * @param  argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartMissionTask */
void StartMissionTask(void *argument)
{
  /* USER CODE BEGIN StartMissionTask */
	Mission_Init();
	/* Infinite loop */
	for (;;) {
		Mission_Update();
		osDelay(100);
	}
  /* USER CODE END StartMissionTask */
}

/* USER CODE BEGIN Header_StartTaskSensorsTask */
/**
 * @brief Function implementing the SensorsTask thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartTaskSensorsTask */
void StartTaskSensorsTask(void *argument)
{
  /* USER CODE BEGIN StartTaskSensorsTask */
	/* Infinite loop */
	for (;;) {
		Sensors_Update();
		osDelay(20); // 10Hz
	}
  /* USER CODE END StartTaskSensorsTask */
}

/* USER CODE BEGIN Header_StartTaskBridgeTask */
/**
 * @brief Function implementing the BridgeTask thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartTaskBridgeTask */
void StartTaskBridgeTask(void *argument)
{
  /* USER CODE BEGIN StartTaskBridgeTask */
	/* Infinite loop */
	for (;;) {
		Bridge_Update();
		osDelay(500); // Enviamos mensaje cada medio segundo
	}
  /* USER CODE END StartTaskBridgeTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */



void StartNavTask(void *argument)
{
    (void)argument;

    /* ============================================
     * 1. VALIDACION DE LA POLITICA ENTRENADA
     * ============================================ */

    uint32_t hash = 2166136261u;
    uint16_t invalidas = 0u;

    dbg_nav_estados_verificados = 0u;
    dbg_nav_validacion = 0u;

    for (uint16_t i = 0u;
         i < ATISQUE_N_ESTADOS;
         i++)
    {
        uint8_t accion =
            ATISQUE_POLITICA_SEMIGRADIENTE[i];

        if (accion > 3u)
        {
            invalidas++;
        }

        hash ^= (uint32_t)accion;
        hash *= 16777619u;

        dbg_nav_estados_verificados++;
    }

    dbg_nav_hash = hash;
    dbg_nav_acciones_invalidas = invalidas;

    if ((hash == 0x2365A586u) &&
        (invalidas == 0u) &&
        (dbg_nav_estados_verificados ==
         ATISQUE_N_ESTADOS))
    {
        dbg_nav_validacion = 1u;
    }
    else
    {
        dbg_nav_validacion = 2u;
    }

    /* ============================================
     * 2. OBSERVACION SIMULADA DEL ROVER
     * ============================================ */

    M5_Observacion_t observacion_prueba = {
        .distancia_m = 10.0,
        .angulo_rel_rad = -0.8028514559,
        .rumbo_conocido = true,
        .volteado = false,
        .bloqueado = false
    };

    /* ============================================
     * 3. CODIFICAR ESTADO SIMULADO
     * ============================================ */

    uint16_t estado_calculado =
        ATISQUE_N_ESTADOS;

    if (M5_StateEncoder_Encode(
            &observacion_prueba,
            &estado_calculado))
    {
        dbg_nav_estado = estado_calculado;
    }
    else
    {
        dbg_nav_estado = ATISQUE_N_ESTADOS;
    }

    /* ============================================
     * 4. CONFIGURAR PERIODO DE NAVEGACION
     * ============================================ */
    /* Guardar la ultima sentencia NMEA procesada */
    static char ultima_sentencia_procesada[100] = {0};
    static M5_DianaVirtual_t diana_virtual = {0};
    TickType_t ultimo_despertar =
        xTaskGetTickCount();

    const TickType_t periodo =
        pdMS_TO_TICKS(1000u);

    /* ============================================
     * 5. CICLO PRINCIPAL DE NAVTASK
     * ============================================ */

    for (;;)
    {
        /* ----------------------------------------
         * CONSULTAR POLITICA SARSA
         * ---------------------------------------- */

        uint16_t estado = dbg_nav_estado;

        if ((dbg_nav_validacion == 1u) &&
            (estado < ATISQUE_N_ESTADOS))
        {
            dbg_nav_accion =
                ATISQUE_POLITICA_SEMIGRADIENTE[estado];
        }
        else
        {
            dbg_nav_accion = 255u;
        }

        /* Contar ejecuciones */
        dbg_nav_ciclos++;


        /* ============================================
         * 6. PROCESAMIENTO PERIODICO DEL GPS
         * ============================================ */
        {
            char sentencia_gps[100] = {0};
            uint32_t edad_gps_ms = 0xFFFFFFFFu;

            bool copia_ok = GPS_GetLatestPositionSentence(
                sentencia_gps,
                sizeof(sentencia_gps),
                &edad_gps_ms
            );

            if (copia_ok)
            {
                sentencia_gps[sizeof(sentencia_gps) - 1u] = '\0';

                dbg_gps_copias_ok++;
                dbg_gps_copia_edad_ms = edad_gps_ms;
                dbg_gps_edad_ms = edad_gps_ms;
                dbg_gps_primer_caracter =
                    (uint8_t)sentencia_gps[0];

                if (edad_gps_ms > 2500u)
                {
                    dbg_gps_sentencias_antiguas++;
                    dbg_gps_estado = (uint8_t)M5_GPS_STALE;
                }
                else if (sentencia_gps[0] != '$')
                {
                    dbg_gps_estado = (uint8_t)M5_GPS_NO_DATA;
                }
                else if (strcmp(
                             sentencia_gps,
                             ultima_sentencia_procesada) == 0)
                {
                    dbg_gps_sentencias_repetidas++;
                }
                else
                {
                    memcpy(
                        ultima_sentencia_procesada,
                        sentencia_gps,
                        sizeof(ultima_sentencia_procesada)
                    );

                    M5_GPS_Fix_t posicion_gps = {0};

                    dbg_parser_pila_antes =
                        osThreadGetStackSpace(NavTaskHandle);

                    dbg_parser_etapa = 1u;
                    dbg_parser_llamadas++;

                    M5_GPS_Status_t resultado =
                        M5_GPS_ParsePosition(
                            sentencia_gps,
                            &posicion_gps
                        );

                    dbg_parser_etapa = 2u;
                    dbg_parser_resultado = (uint8_t)resultado;
                    dbg_parser_completadas++;
                    dbg_gps_nuevas_procesadas++;

                    dbg_gps_estado = (uint8_t)resultado;

                    if (resultado == M5_GPS_VALID)
                    {
                        dbg_gps_fixes_validos++;

                        dbg_gps_ultima_posicion_valida =
                            posicion_gps;

                        dbg_gps_latitud =
                            posicion_gps.latitude_deg;

                        dbg_gps_longitud =
                            posicion_gps.longitude_deg;

                        dbg_gps_satelites =
                            posicion_gps.satellites;

                        /* ============================================
                         * DIANA VIRTUAL A 50 METROS
                         * ============================================ */

                        double distancia_diana = 0.0;
                        double rumbo_diana_deg = 0.0;

                        bool diana_lista = M5_DianaVirtual_Actualizar(
                            &diana_virtual,
                            posicion_gps.latitude_deg,
                            posicion_gps.longitude_deg,
                            &distancia_diana,
                            &rumbo_diana_deg
                        );

                        /* Diagnostico del establecimiento de la diana */
                        dbg_diana_muestras = diana_virtual.muestras;
                        dbg_diana_fijada =
                            diana_virtual.fijada ? 1u : 0u;

                        if (diana_lista && (dbg_nav_validacion == 1u))
                        {
                            dbg_diana_latitud =
                                diana_virtual.latitud_objetivo;

                            dbg_diana_longitud =
                                diana_virtual.longitud_objetivo;

                            dbg_diana_distancia_m = distancia_diana;

                            dbg_diana_rumbo_objetivo_deg =
                                rumbo_diana_deg;

                            /* Construir estado para la politica */
                            M5_Observacion_t obs_diana = {
                                .distancia_m = distancia_diana,
                                .angulo_rel_rad = 0.0,
                                .rumbo_conocido = false,
                                .volteado = false,
                                .bloqueado = false
                            };

                            /* Opcional: simular un rumbo conocido */
                            if (dbg_rumbo_simulado_activo != 0u)
                            {
                                obs_diana.rumbo_conocido = true;

                                obs_diana.angulo_rel_rad =
                                    (dbg_rumbo_simulado_deg -
                                     rumbo_diana_deg) *
                                    0.017453292519943295;
                            }

                            uint16_t estado_virtual = ATISQUE_N_ESTADOS;

                            if (M5_StateEncoder_Encode(
                                    &obs_diana,
                                    &estado_virtual))
                            {
                                dbg_diana_estado_politica =
                                    estado_virtual;

                                dbg_diana_accion_politica =
                                    ATISQUE_POLITICA_SEMIGRADIENTE[
                                        estado_virtual
                                    ];
                            }
                            else
                            {
                                dbg_diana_estado_politica =
                                    ATISQUE_N_ESTADOS;

                                dbg_diana_accion_politica = 255u;
                            }
                        }
                    }

                    dbg_parser_pila_despues =
                        osThreadGetStackSpace(NavTaskHandle);

                    dbg_parser_etapa = 3u;
                }
            }
            else
            {
                dbg_gps_copias_fallidas++;

                dbg_gps_copia_edad_ms = 0xFFFFFFFFu;
                dbg_gps_edad_ms = 0xFFFFFFFFu;

                dbg_gps_primer_caracter = 0u;
                dbg_gps_estado = (uint8_t)M5_GPS_NO_DATA;
            }
        }

        /* ============================================
         * DIAGNOSTICO DE MEMORIA FREERTOS
         * ============================================ */

        if (NavTaskHandle != NULL)
        {
            dbg_pila_nav_bytes =
                osThreadGetStackSpace(NavTaskHandle);
        }

        if (BridgeTaskHandle != NULL)
        {
            dbg_pila_bridge_bytes =
                osThreadGetStackSpace(BridgeTaskHandle);
        }

        if (SensorsTaskHandle != NULL)
        {
            dbg_pila_sensors_bytes =
                osThreadGetStackSpace(SensorsTaskHandle);
        }

        if (MissionTaskHandle != NULL)
        {
            dbg_pila_mission_bytes =
                osThreadGetStackSpace(MissionTaskHandle);
        }


        /* ========================================
         * 7. ESPERAR EL SIGUIENTE CICLO
         * ======================================== */
        /* Memoria dinamica libre del kernel FreeRTOS */
        dbg_heap_libre = xPortGetFreeHeapSize();
        vTaskDelayUntil(
            &ultimo_despertar,
            periodo
        );
    }
}


/* USER CODE END Application */

