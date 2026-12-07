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
#include "Motor_Manager.h"
#include <string.h>
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define ATISQUE_LED_SARSA_TEST   0
#define ATISQUE_LED_GPS_TEST     1
#define ATISQUE_LED_ANGULAR_TEST 1

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* Lecturas calculadas en Sensors_Manager.c */
extern volatile float dbg_gyro_giro_rel_deg;
extern volatile uint8_t dbg_gyro_cal_listo;

/* Referencia de orientacion GPS + giroscopio */
volatile uint8_t dbg_ref_orientacion_solicitar = 0u;

/* 1 = avance respecto al frente del rover
 * 2 = retroceso respecto al frente del rover
 */
volatile uint8_t dbg_ref_orientacion_modo = 1u;
/* Rumbo inicial introducido manualmente */
volatile double dbg_ref_orientacion_manual_deg = 0.0;

/* 0 = sin referencia
 * 1 = referencia establecida
 * 2 = solicitud rechazada
 */
volatile uint8_t dbg_ref_orientacion_estado = 0u;
volatile uint32_t dbg_ref_orientacion_eventos = 0u;
volatile uint32_t dbg_ref_orientacion_tick_ms = 0u;
volatile double dbg_ref_orientacion_geo_deg = 0.0;
volatile float dbg_ref_gyro_deg = 0.0f;

volatile double dbg_orientacion_rover_deg = 0.0;
volatile double dbg_angulo_rel_diana_deg = 999.0;

volatile uint32_t dbg_heap_antes_nav = 0u;
volatile uint32_t dbg_heap_despues_nav = 0u;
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

/* Diagnostico SARSA con orientacion estimada */
volatile uint16_t dbg_nav_estado_angular_prueba = ATISQUE_N_ESTADOS;
volatile uint8_t dbg_nav_accion_angular_prueba = 255u;
volatile uint8_t dbg_nav_sector_angular_prueba = 8u;

/* ============================================
 * VARIABLES DE DIAGNOSTICO GPS
 * ============================================ */

volatile uint8_t dbg_gps_estado = M5_GPS_NO_DATA;
/* Prueba de seguridad: 0 = GPS normal, 1 = fallo simulado */
volatile uint8_t dbg_gps_fallo_simulado = 0u;
volatile uint32_t dbg_gps_edad_ms = 0xFFFFFFFFu;

volatile double dbg_gps_latitud = 0.0;

volatile double dbg_gps_longitud = 0.0;
/* Diagnostico del rumbo de desplazamiento GPS */
volatile double dbg_rumbo_gps_deg = 0.0;
volatile double dbg_rumbo_gps_tramo_m = 0.0;
volatile uint8_t dbg_rumbo_gps_valido = 0u;
volatile uint32_t dbg_rumbo_gps_edad_ms = 0xFFFFFFFFu;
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

  /* Medir memoria antes de crear NavTask */
  dbg_heap_antes_nav =
      (uint32_t)xPortGetFreeHeapSize();

  /* Crear la tarea de navegacion SARSA */
  NavTaskHandle = osThreadNew(
      StartNavTask,
      NULL,
      &NavTask_attributes
  );

  /* Medir memoria despues del intento */
  dbg_heap_despues_nav =
      (uint32_t)xPortGetFreeHeapSize();

  /* Registrar si se creo correctamente */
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
    (void)argument;

    Mission_Init();

    uint32_t ultimo_evento_ref = dbg_ref_orientacion_eventos;
    uint8_t pulsos_restantes = 0u;
    uint8_t led_encendido = 0u;
    uint32_t siguiente_cambio = HAL_GetTick();

    /* LED integrado inicialmente apagado */
    HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, GPIO_PIN_RESET);

    for (;;)
    {
        /* Mantener la mision normal */
        Mission_Update();

        /* Detectar nueva solicitud procesada */
        uint32_t evento_ref = dbg_ref_orientacion_eventos;
        uint8_t estado_ref = dbg_ref_orientacion_estado;

        if (evento_ref != ultimo_evento_ref)
        {
            ultimo_evento_ref = evento_ref;

            if (estado_ref == 1u)
            {
                pulsos_restantes = 1u;
            }
            else if (estado_ref == 2u)
            {
                pulsos_restantes = 2u;
            }
            else
            {
                pulsos_restantes = 0u;
            }

            led_encendido = 0u;

            HAL_GPIO_WritePin(
                LD3_GPIO_Port, LD3_Pin, GPIO_PIN_RESET
            );

            siguiente_cambio = HAL_GetTick();
        }

        /* Control del LED sin bloquear FreeRTOS */
        uint32_t ahora = HAL_GetTick();

        if ((pulsos_restantes > 0u) &&
            ((int32_t)(ahora - siguiente_cambio) >= 0))
        {
            if (led_encendido == 0u)
            {
                /* Encender LED durante 800 ms */
                HAL_GPIO_WritePin(
                    LD3_GPIO_Port, LD3_Pin, GPIO_PIN_SET
                );

                led_encendido = 1u;
                siguiente_cambio = ahora + 800u;
            }
            else
            {
                /* Apagar LED durante 400 ms */
                HAL_GPIO_WritePin(
                    LD3_GPIO_Port, LD3_Pin, GPIO_PIN_RESET
                );

                led_encendido = 0u;
                pulsos_restantes--;
                siguiente_cambio = ahora + 400u;
            }
        }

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

/* Normalizar angulo geografico entre 0 y 360 grados */
static double ATISQUE_Normalizar360(double angulo)
{
    double resultado = fmod(angulo, 360.0);

    if (resultado < 0.0)
    {
        resultado += 360.0;
    }

    return resultado;
}

/* Normalizar angulo relativo entre -180 y +180 grados */
static double ATISQUE_Normalizar180(double angulo)
{
    return ATISQUE_Normalizar360(angulo + 180.0) - 180.0;
}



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
#if ATISQUE_LED_SARSA_TEST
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
#else
    dbg_nav_estado = ATISQUE_N_ESTADOS;
    dbg_nav_accion = 255u;
#endif
    /* ============================================
     * 4. CONFIGURAR PERIODO DE NAVEGACION
     * ============================================ */
    /* Guardar la ultima sentencia NMEA procesada */
    static char ultima_sentencia_procesada[100] = {0};
    static M5_DianaVirtual_t diana_virtual = {0};
    /* Referencia para estimar el rumbo de desplazamiento */

    static uint8_t rumbo_gps_tiene_referencia = 0u;

    static double rumbo_gps_lat_ref = 0.0;
    static double rumbo_gps_lon_ref = 0.0;

    static uint32_t rumbo_gps_tick_ref = 0u;
    static uint32_t rumbo_gps_tick_ultimo = 0u;
    TickType_t ultimo_despertar =
        xTaskGetTickCount();

    const TickType_t periodo =
        pdMS_TO_TICKS(1000u);

    /* ============================================
     * 5. CICLO PRINCIPAL DE NAVTASK
     * ============================================ */

    for (;;)
    {

#if ATISQUE_LED_SARSA_TEST

    /*
     * ATISQUE - Prueba de SARSA con LED.
     *
     * Simula diferentes direcciones relativas
     * entre el rover y la diana.
     *
     * La politica decide la accion.
     */

    static const double angulos_prueba[4] =
    {
        0.0,                  /* 0 grados */
        1.5707963267948966,   /* 90 grados */
        3.1415926535897932,   /* 180 grados */
       -2.3561944901923450    /* -135 grados */
    };

    uint32_t indice_prueba = dbg_nav_ciclos % 4u;

    M5_Observacion_t obs_led =
    {
        .distancia_m = 10.0,
        .angulo_rel_rad = angulos_prueba[indice_prueba],
        .rumbo_conocido = true,
        .volteado = false,
        .bloqueado = false
    };

    uint16_t estado_led = ATISQUE_N_ESTADOS;

    if (M5_StateEncoder_Encode(
            &obs_led,
            &estado_led))
    {
        dbg_nav_estado = estado_led;
    }
    else
    {
        dbg_nav_estado = ATISQUE_N_ESTADOS;
    }

#endif


    /* ----------------------------------------
     * CONSULTAR POLITICA SARSA (PRUEBA LED)
     * ---------------------------------------- */

    #if ATISQUE_LED_SARSA_TEST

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

    #endif


        #if ATISQUE_LED_SARSA_TEST

            if ((dbg_nav_validacion == 1u) &&
                (estado < ATISQUE_N_ESTADOS) &&
                (dbg_nav_accion <= ATISQUE_DERECHA))
            {
                /* La accion proviene de SARSA */
                Motor_Manager_Execute(dbg_nav_accion);
            }
            else
            {
                /* Estado o accion invalida: detener */
                Motor_Manager_Stop();
            }

#elif !ATISQUE_LED_GPS_TEST

    /* Ninguna prueba activa: salidas apagadas */
    Motor_Manager_Stop();

#endif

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
                         * ESTIMAR RUMBO DE DESPLAZAMIENTO CON GPS
                         * ============================================ */

                        const double RAD = 0.017453292519943295;
                        const double DEG = 57.29577951308232;
                        const double R_TIERRA = 6371000.0;

                        uint32_t ahora_gps_ms = HAL_GetTick();

                        if (rumbo_gps_tiene_referencia == 0u)
                        {
                            /* Primera posicion valida */
                            rumbo_gps_lat_ref = posicion_gps.latitude_deg;
                            rumbo_gps_lon_ref = posicion_gps.longitude_deg;

                            rumbo_gps_tick_ref = ahora_gps_ms;
                            rumbo_gps_tiene_referencia = 1u;
                        }
                        else
                        {
                            /* Diferencias respecto a la referencia */
                            double lat_actual = posicion_gps.latitude_deg;
                            double lon_actual = posicion_gps.longitude_deg;

                            double lat_media =
                                (lat_actual + rumbo_gps_lat_ref) * 0.5 * RAD;

                            double norte_m =
                                (lat_actual - rumbo_gps_lat_ref) *
                                RAD * R_TIERRA;

                            double este_m =
                                (lon_actual - rumbo_gps_lon_ref) *
                                RAD * R_TIERRA * cos(lat_media);

                            /* Desplazamiento horizontal */
                            double tramo_m = sqrt(
                                norte_m * norte_m +
                                este_m * este_m
                            );

                            dbg_rumbo_gps_tramo_m = tramo_m;

                            /*
                             * Exigir desplazamiento suficiente para
                             * reducir efectos del ruido del GPS.
                             */
                            if ((tramo_m >= 3.0) &&
                                ((ahora_gps_ms - rumbo_gps_tick_ref) >= 4000u))
                            {
                                /* Rumbo geografico: 0 Norte, 90 Este */
                                double rumbo = atan2(este_m, norte_m) * DEG;

                                if (rumbo < 0.0)
                                {
                                    rumbo += 360.0;
                                }

                                dbg_rumbo_gps_deg = rumbo;
                                dbg_rumbo_gps_valido = 1u;

                                rumbo_gps_tick_ultimo = ahora_gps_ms;

                                /* Reiniciar referencia para el siguiente tramo */
                                rumbo_gps_lat_ref = lat_actual;
                                rumbo_gps_lon_ref = lon_actual;
                                rumbo_gps_tick_ref = ahora_gps_ms;
                            }
                        }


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
         * VALIDEZ DEL RUMBO GPS
         * ============================================ */

        uint32_t ahora_rumbo_ms = HAL_GetTick();

        if (rumbo_gps_tick_ultimo != 0u)
        {
            dbg_rumbo_gps_edad_ms =
                ahora_rumbo_ms - rumbo_gps_tick_ultimo;
        }
        else
        {
            dbg_rumbo_gps_edad_ms = 0xFFFFFFFFu;
        }

        /* Invalidar rumbo cuando no hay datos confiables */
        if ((dbg_gps_estado != (uint8_t)M5_GPS_VALID) ||
            (dbg_gps_edad_ms > 2500u) ||
            (dbg_gps_fallo_simulado != 0u) ||
            (dbg_rumbo_gps_edad_ms > 15000u))
        {
            dbg_rumbo_gps_valido = 0u;
        }

        /* Perder la referencia si se pierde el GPS */
        if ((dbg_gps_estado != (uint8_t)M5_GPS_VALID) ||
            (dbg_gps_edad_ms > 2500u))
        {
            rumbo_gps_tiene_referencia = 0u;
        }

        /* ============================================
         * REFERENCIA GPS + GIROSCOPIO
         * SOLO DIAGNOSTICO DE ORIENTACION
         * ============================================ */


        /* ============================================
         * REFERENCIA MANUAL O GPS
         * ============================================ */

        if (dbg_ref_orientacion_solicitar != 0u)
        {
            uint8_t referencia_aceptada = 0u;
            double rumbo_referencia = 0.0;

            /* MODO 3: REFERENCIA MANUAL */
            if (dbg_ref_orientacion_modo == 3u)
            {
                if ((dbg_gyro_cal_listo == 1u) &&
                    isfinite(dbg_ref_orientacion_manual_deg) &&
                    (dbg_ref_orientacion_manual_deg >= 0.0) &&
                    (dbg_ref_orientacion_manual_deg < 360.0))
                {
                    rumbo_referencia =
                        dbg_ref_orientacion_manual_deg;

                    referencia_aceptada = 1u;
                }
            }

            /* MODOS 1 Y 2: REFERENCIA GPS */
            else if ((dbg_ref_orientacion_modo == 1u ||
                      dbg_ref_orientacion_modo == 2u) &&
                     (dbg_gyro_cal_listo == 1u) &&
                     (dbg_rumbo_gps_valido == 1u) &&
                     (dbg_rumbo_gps_edad_ms <= 15000u) &&
                     (dbg_gps_estado == (uint8_t)M5_GPS_VALID) &&
                     (dbg_gps_edad_ms <= 2500u) &&
                     (dbg_gps_fallo_simulado == 0u))
            {
                rumbo_referencia = dbg_rumbo_gps_deg;

                if (dbg_ref_orientacion_modo == 2u)
                {
                    rumbo_referencia += 180.0;
                }

                referencia_aceptada = 1u;
            }

            if (referencia_aceptada == 1u)
            {
                dbg_ref_orientacion_geo_deg =
                    ATISQUE_Normalizar360(rumbo_referencia);

                dbg_ref_gyro_deg = dbg_gyro_giro_rel_deg;

                dbg_ref_orientacion_tick_ms = HAL_GetTick();

                dbg_ref_orientacion_estado = 1u;
            }
            else
            {
                dbg_ref_orientacion_estado = 2u;
            }
            dbg_ref_orientacion_eventos++;
            dbg_ref_orientacion_solicitar = 0u;
        }


        /* ============================================
         * ACTUALIZAR ORIENTACION ESTIMADA
         * ============================================ */

        if ((dbg_ref_orientacion_estado == 1u) &&
            (dbg_gyro_cal_listo == 1u))
        {
            double giro_desde_referencia =
                (double)dbg_gyro_giro_rel_deg -
                (double)dbg_ref_gyro_deg;

            /* Giro horario del MPU6500 es negativo;
               rumbo geografico horario es positivo */
            dbg_orientacion_rover_deg =
                ATISQUE_Normalizar360(
                    dbg_ref_orientacion_geo_deg -
                    giro_desde_referencia
                );

            if ((dbg_diana_fijada == 1u) &&
                (dbg_gps_estado == (uint8_t)M5_GPS_VALID) &&
                (dbg_gps_edad_ms <= 2500u) &&
                (dbg_gps_fallo_simulado == 0u))
            {
                /*
                 * Angulo positivo = diana a la izquierda.
                 * Consistente con M5_StateEncoder.
                 */
                dbg_angulo_rel_diana_deg =
                    ATISQUE_Normalizar180(
                        dbg_orientacion_rover_deg -
                        dbg_diana_rumbo_objetivo_deg
                    );
            }
            else
            {
                dbg_angulo_rel_diana_deg = 999.0;
            }
        }
        else
        {
            dbg_angulo_rel_diana_deg = 999.0;
        }

        /* ============================================
         * PRUEBA ANGULAR SARSA - SOLO DIAGNOSTICO
         * ============================================ */

        dbg_nav_estado_angular_prueba = ATISQUE_N_ESTADOS;
        dbg_nav_accion_angular_prueba = 255u;
        dbg_nav_sector_angular_prueba = 8u;

        if ((dbg_ref_orientacion_estado == 1u) &&
            (dbg_gyro_cal_listo == 1u) &&
            (dbg_nav_validacion == 1u) &&
            (dbg_diana_fijada == 1u) &&
            (dbg_gps_estado == (uint8_t)M5_GPS_VALID) &&
            (dbg_gps_edad_ms <= 2500u) &&
            (dbg_gps_fallo_simulado == 0u) &&
            isfinite(dbg_angulo_rel_diana_deg) &&
            (dbg_angulo_rel_diana_deg >= -180.0) &&
            (dbg_angulo_rel_diana_deg <= 180.0) &&
            isfinite(dbg_diana_distancia_m) &&
            (dbg_diana_distancia_m >= 0.0))
        {
            M5_Observacion_t obs_angular = {
                .distancia_m = dbg_diana_distancia_m,
                .angulo_rel_rad =
                    dbg_angulo_rel_diana_deg * 0.017453292519943295,
                .rumbo_conocido = true,
                .volteado = false,
                .bloqueado = false
            };

            uint16_t estado_angular = ATISQUE_N_ESTADOS;

            if (M5_StateEncoder_Encode(
                    &obs_angular,
                    &estado_angular))
            {
                dbg_nav_estado_angular_prueba = estado_angular;

                dbg_nav_sector_angular_prueba =
                    (uint8_t)((estado_angular / 4u) % 9u);

                dbg_nav_accion_angular_prueba =
                    ATISQUE_POLITICA_SEMIGRADIENTE[estado_angular];
            }
        }

        /* ============================================
         * NAVEGACION REAL GPS -> SARSA
         * ============================================ */

        if ((dbg_gps_fallo_simulado == 0u) &&
            (dbg_nav_validacion == 1u) &&
            (dbg_diana_fijada == 1u) &&
            (dbg_gps_estado == (uint8_t)M5_GPS_VALID) &&
            (dbg_gps_edad_ms <= 2500u) &&
            (dbg_diana_estado_politica < ATISQUE_N_ESTADOS) &&
            (dbg_diana_accion_politica < 4u))

        {
            /* Estado obtenido de la distancia GPS real */
            dbg_nav_estado = dbg_diana_estado_politica;

            /* Accion de la politica SARSA entrenada */
            dbg_nav_accion = dbg_diana_accion_politica;
        }
        else
        {
            /* Sin GPS valido o sin diana: no hay decision */
            dbg_nav_estado = ATISQUE_N_ESTADOS;
            dbg_nav_accion = 255u;
        }

        /* ============================================
         * PRUEBA GPS REAL -> SARSA -> LED
         * ============================================ */


        /* ============================================
         * PRUEBA GPS -> SARSA ANGULAR -> LED
         * ============================================ */

        #if ATISQUE_LED_GPS_TEST

        /* Verificar seguridad general de navegacion */
        if ((dbg_gps_fallo_simulado == 0u) &&
            (dbg_nav_validacion == 1u) &&
            (dbg_diana_fijada == 1u) &&
            (dbg_gps_estado == (uint8_t)M5_GPS_VALID) &&
            (dbg_gps_edad_ms <= 2500u) &&
            (dbg_nav_estado < ATISQUE_N_ESTADOS) &&
            (dbg_nav_accion <= ATISQUE_DERECHA))
        {
        #if ATISQUE_LED_ANGULAR_TEST

            /* Verificar orientacion y estado angular */
            if ((dbg_ref_orientacion_estado == 1u) &&
                (dbg_ref_orientacion_tick_ms != 0u) &&
                ((uint32_t)(HAL_GetTick() -
                  dbg_ref_orientacion_tick_ms) <= 60000u) &&
                (dbg_gyro_cal_listo == 1u) &&
                (dbg_nav_sector_angular_prueba < 8u) &&
                (dbg_nav_estado_angular_prueba <
                 ATISQUE_N_ESTADOS) &&
                (dbg_nav_accion_angular_prueba <=
                 ATISQUE_DERECHA))
            {
                /* Accion seleccionada con orientacion */
                Motor_Manager_Execute(
                    dbg_nav_accion_angular_prueba
                );
            }
            else
            {
                /* Referencia o sector no confiable */
                Motor_Manager_Stop();
            }

        #else

            /* Modo anterior: SARSA sin rumbo conocido */
            Motor_Manager_Execute(dbg_nav_accion);

        #endif
        }
        else
        {
            /* Sin GPS valido o fallo de navegacion */
            Motor_Manager_Stop();
        }

        #endif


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

