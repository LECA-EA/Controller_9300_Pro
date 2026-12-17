// ============================================================================
// CONTROLLER 9300 ARO/SAT - PROTOCOLO DE COMUNICACIONES Y CONSTANTES GLOBALES
// Fichero: Protocolo9300.h
// Versión: 1.0.20
// Autor: EA2EBK
// Fecha: Diciembre 2026
// ----------------------------------------------------------------------------
// CAMBIOS v1.0.20
// --------------
//  · CMD_HOMING usa paramByte para seleccionar un único eje: 1=C1, 2=C2,
//    3=M3 (azimut), 4=M4 (elevación). No existe homing global.
//  · PayloadComando mantiene su estructura y tamaño de 43 B; Maestro y
//    Esclavo deben usar juntos esta semántica de paramByte.
// ============================================================================
// CAMBIOS v1.0.19
// --------------
//  · VERSION_FIRMWARE = "1.0.19".
//  · La configuración de estación (indicativo, país, región IARU y locator)
//    se guarda solo en el Maestro. El locator puede calcularse desde el GPS.
//  · Sin cambios en payloads, comandos ni comunicación UDP: el GPS ya entrega
//    coordenadas al Maestro en PayloadTramaB.
// ============================================================================
// CAMBIOS v1.0.18
// --------------
//  · VERSION_FIRMWARE = "1.0.18".
//  · Sin cambios funcionales respecto a v1.0.17. Los cambios de esta versión
//    están en Payload.h (PayloadTramaB 24 B con dia/mes/anio; PayloadTramaA
//    con perfilActivo), en GPS.h (getters dia/mes/anio), en PantallaDWIN.h
//    (24 VPs nuevos: viento, parking, calefactor, sintonía, meteo, telemetría,
//    fecha/hora, perfil, botones C1±/C2±) y en los dos .ino (Maestro y
//    Esclavo) para rellenar perfilActivo y manejar los 4 botones táctiles
//    nuevos.
// ============================================================================
// CAMBIOS v1.0.17 (heredados)
// ---------------------------
//  · Los structs de payloads se han movido a Payload.h. Este fichero ahora
//    solo contiene constantes, enums, comandos, tramas, flags y utilidades.
//  · flags_sistema ampliado a uint64_t para acomodar los nuevos flags de
//    viento (bits 32..34) y parking (bits 35..40) sin tocar los existentes.
//  · Nuevos comandos:
//      0x34 CMD_SET_WIND_LIMIT       valor1 = límite km/h de parking
//                                     valor2 = límite km/h de desparking
//      0x35 CMD_FORZAR_PARKING       activa parking forzado (toggle)
//      0x36 CMD_DESPARKING           sale del parking forzado
//      0x37 CMD_GET_WIND_STATUS      pide PayloadWindStatus (13 B)
//      0x38 CMD_SET_HEAT             paramByte = 0/1 (calefactor)
//      0x39 CMD_SET_WIND_TOLERANCIA  valor1 = tolerancia en grados (5..45)
//  · Nueva trama TRAMA_WIND_STATUS = 0xC9.
//  · Constantes nuevas: WIND_DEFAULT_* para límites por defecto.
//  · Claves NVS nuevas: cfg_red sigue en 0..3; wind_lim, wind_desc,
//    wind_tol, heat_on (ver .ino para la persistencia).
//  · Los static_assert de tamaño de los structs se han movido a Payload.h.
//    Aquí se conservan los de los buffers de red (TAMANO_PAYLOAD_MAX).
// ============================================================================

#ifndef PROTOCOLO_9300_H
#define PROTOCOLO_9300_H

#ifndef REGION_ITU_ACTIVA
#define REGION_ITU_ACTIVA           1
#endif

#include <Arduino.h>
#include <stdint.h>
#include <string.h>

#include "CAT_Radio.h"
#include "Antenas.h"
#include "Bandplan.h"
#include "Payload.h"

// ============================================================================
// VERSIÓN Y DATOS DEL PRODUCTO
// ============================================================================
#define VERSION_FIRMWARE        "1.0.20"
#define VERSION_FECHA           "Dic-2026"
#define AUTOR                   "EA2EBK"
#define PRODUCTO                "CONTROLLER 9300 ARO/SAT"

// ============================================================================
// MODOS DE ANTENA
// ============================================================================
#define MODO_ARO_HF             0
#define MODO_SATELITE_AZEL      1

// ============================================================================
// PROTOCOLOS DE ROTOR PC
// ============================================================================
#define ROTOR_AUTO              0
#define ROTOR_EASYCOMM2         1
#define ROTOR_YAESU_GS232       2
#define ROTOR_HYGAIN_DCU1       3
#define ROTOR_M2_ORION          4

// ============================================================================
// MODOS DE PTT (Maestro -> rig)
// ============================================================================
#define PTT_MODO_AUTO           0
#define PTT_MODO_CAT            1
#define PTT_MODO_OPTO           2
#define PTT_MODO_AMBOS          3

#define AUTOTUNE_POTENCIA_MAX_SEGURA_W  12.0f

// ============================================================================
// COMUNICACIONES UDP + AES-256-GCM
// ============================================================================
#define PUERTO_UDP_DEFECTO      12345
#define TAMANO_IV_GCM           12
#define TAMANO_TAG_GCM          16
#define TAMANO_PAYLOAD_MAX      256
#define TAMANO_PAQUETE_UDP_MAX  (TAMANO_IV_GCM + TAMANO_PAYLOAD_MAX + TAMANO_TAG_GCM)

// ============================================================================
// CÓDIGOS DE COMANDO (Maestro -> Esclavo)
// ============================================================================
#define CMD_RESYNC              0x01
#define CMD_HEARTBEAT           0x02

#define CMD_MOVER_M3            0x10
#define CMD_MOVER_M4            0x11
#define CMD_MOVER_SATELITE      0x12
#define CMD_MOVER_C1            0x13
#define CMD_MOVER_MANUAL        0x14

#define CMD_STOP_ALL            0x20
#define CMD_SAVE                0x21
#define CMD_HOMING              0x22
#define CMD_CALIBRAR_BRUJULA    0x23

// Valor de paramByte para CMD_HOMING (un solo motor por solicitud).
#define HOMING_EJE_C1                  1
#define HOMING_EJE_C2                  2
#define HOMING_EJE_M3_AZIMUT           3
#define HOMING_EJE_M4_ELEVACION        4

#define CMD_AUTOTUNE            0x30
#define CMD_SET_POTENCIA        0x31
#define CMD_SET_FRECUENCIA      0x32
#define CMD_RELE_RF             0x33

// --- NUEVOS v1.0.17: viento y parking ---
#define CMD_SET_WIND_LIMIT      0x34
#define CMD_FORZAR_PARKING      0x35
#define CMD_DESPARKING          0x36
#define CMD_GET_WIND_STATUS     0x37
#define CMD_SET_HEAT            0x38
#define CMD_SET_WIND_TOLERANCIA 0x39

#define CMD_GET_EVENTOS         0x40

#define CMD_SET_ANTENA          0x50
#define CMD_SET_BANDA           0x51
#define CMD_SET_BANDA_ANTENA    0x52
#define CMD_SET_NOMBRE_ANTENA   0x53
#define CMD_SET_MOTORES_ANTENA  0x54
#define CMD_GET_CONFIG_ANTENAS  0x55

#define CMD_SET_CONFIG_RED      0x60
#define CMD_SET_CLAVE_AES       0x61
#define CMD_SET_CALIBRACION_PUNTO 0x62
#define CMD_GET_CALIBRACION     0x63
#define CMD_SET_RELE_MAP        0x64
#define CMD_SET_RELE_ESTADO     0x65
#define CMD_GET_RELE_MAP        0x66

#define CMD_SET_MOTOR_CONFIG    0x70
#define CMD_SET_ENCODER_CONFIG  0x71
#define CMD_GET_MOTOR_CONFIG    0x72
#define CMD_GET_ENCODER_CONFIG  0x73

// ============================================================================
// IDENTIFICADORES DE TRAMA
// ============================================================================
#define TRAMA_SISTEMA_A         0xA1
#define TRAMA_GPS_B             0xB2
#define TRAMA_COMANDO           0xC3
#define TRAMA_CALIBRACION       0xC4
#define TRAMA_RELE_MAP          0xC5
#define TRAMA_CONFIG_ACK        0xC6
#define TRAMA_MOTOR_CONFIG      0xC7
#define TRAMA_ENCODER_CONFIG    0xC8
#define TRAMA_WIND_STATUS       0xC9

// ============================================================================
// ESTADOS DE MOTOR
// ============================================================================
#define MOTOR_IDLE              0
#define MOTOR_MOVIENDO_C1       1
#define MOTOR_MOVIENDO_C2       2
#define MOTOR_MOVIENDO_M3       3
#define MOTOR_MOVIENDO_M4       4
#define MOTOR_HOMING            5
#define MOTOR_CALIBRANDO        6
#define MOTOR_ERROR             7
#define MOTOR_AUTOTUNE          8

// ============================================================================
// FLAGS DEL SISTEMA (uint64_t)
// ============================================================================
// Bits 0..31: flags originales de v1.0.16 (mismo significado).
// Bits 32..40: flags nuevos de v1.0.17 (viento, parking y calefactor).
// Bits 41..63: reservados para futuras ampliaciones.
//
// IMPORTANTE: usar siempre 1ULL << n (no 1UL) para que el flag tenga 64
// bits y no se trunque al asignarlo a flags_sistema.
// ============================================================================

// --- Bits 0..31: flags originales (sin cambios de significado) ---
#define FLAG_BNO_AZ_ERROR           (1ULL << 0)
#define FLAG_BNO_EL_ERROR           (1ULL << 1)
#define FLAG_ADS_RF_ERROR           (1ULL << 2)
#define FLAG_INA228_ERROR           (1ULL << 3)
#define FLAG_CLIMA_ERROR            (1ULL << 4)
#define FLAG_GPS_ERROR              (1ULL << 5)
#define FLAG_FC_ACTIVO              (1ULL << 6)
#define FLAG_WATCHDOG               (1ULL << 7)
#define FLAG_NONCE_ERROR            (1ULL << 8)
#define FLAG_AES_ERROR              (1ULL << 9)
#define FLAG_SOBRECORRIENTE         (1ULL << 10)
#define FLAG_TEMP_ALTA              (1ULL << 11)
#define FLAG_BANDA_NO_COMPATIBLE    (1ULL << 12)
#define FLAG_MODO_DEGRADADO         (1ULL << 13)
#define FLAG_ENCODER_MOTOR_C1_DEG   (1ULL << 14)
#define FLAG_ENCODER_EJE_C1_DEG     (1ULL << 15)
#define FLAG_ENCODER_MOTOR_C2_DEG   (1ULL << 16)
#define FLAG_ENCODER_EJE_C2_DEG     (1ULL << 17)
#define FLAG_ENCODER_MOTOR_M3_DEG   (1ULL << 18)
#define FLAG_ENCODER_EJE_M3_DEG     (1ULL << 19)
#define FLAG_ENCODER_MOTOR_M4_DEG   (1ULL << 20)
#define FLAG_ENCODER_EJE_M4_DEG     (1ULL << 21)
#define FLAG_MOTOR_C1_DEG           (1ULL << 22)
#define FLAG_MOTOR_C2_DEG           (1ULL << 23)
#define FLAG_MOTOR_M3_DEG           (1ULL << 24)
#define FLAG_MOTOR_M4_DEG           (1ULL << 25)
#define FLAG_FC_C1_DEG              (1ULL << 26)
#define FLAG_FC_C2_DEG              (1ULL << 27)
#define FLAG_FC_M3_DEG              (1ULL << 28)
#define FLAG_FC_M4_DEG              (1ULL << 29)
#define FLAG_TCA9555_DEG            (1ULL << 30)
#define FLAG_GPS_DEG                (1ULL << 31)

// --- Bits 32..40: flags nuevos v1.0.17 ---
#define FLAG_WIND_ALTA              (1ULL << 32)
#define FLAG_WIND_RAFAGA            (1ULL << 33)
#define FLAG_WIND_CAOTICO           (1ULL << 34)
#define FLAG_PARKING_ACTIVO         (1ULL << 35)
#define FLAG_PARKING_FORZADO        (1ULL << 36)
#define FLAG_PARKING_SEGUIR_VIENTO  (1ULL << 37)
#define FLAG_PARKING_FIJAR_CERO     (1ULL << 38)
#define FLAG_WIND_SENSOR_ERROR      (1ULL << 39)
#define FLAG_HEAT_ON                (1ULL << 40)

// ============================================================================
// DIRECCIONES I2C
// ============================================================================
#define I2C_ADDR_ADS_RF         0x48
#define I2C_ADDR_INA228         0x40
#define I2C_ADDR_BNO_AZ         0x4A
#define I2C_ADDR_BNO_EL         0x4B
#define I2C_ADDR_AHT20          0x38
#define I2C_ADDR_BMP280         0x76
#define I2C_ADDR_MCP1           0x20
#define I2C_ADDR_MCP2           0x21
#define I2C_ADDR_TCA9555        0x22
#define I2C_ADDR_SC16IS752_DEFECTO  0x48
#define I2C_ADDR_SC16IS752_ALT      0x49

// ============================================================================
// PARÁMETROS MECÁNICOS
// ============================================================================
#define RATIO_C1_DEFECTO            50
#define RATIO_C2_DEFECTO            50
#define RATIO_M3_DEFECTO            17
#define RATIO_M4_DEFECTO            17

#define BACKLASH_C1_DEFECTO         45
#define BACKLASH_C2_DEFECTO         45
#define BACKLASH_M3_DEFECTO         20
#define BACKLASH_M4_DEFECTO         20

#define MICROPASOS_TB6600           16
#define PASOS_POR_VUELTA_MOTOR      200
#define PULSOS_POR_VUELTA_C1_C2     (PASOS_POR_VUELTA_MOTOR * MICROPASOS_TB6600 * RATIO_C1_DEFECTO)
#define PULSOS_POR_VUELTA_M3_M4     (PASOS_POR_VUELTA_MOTOR * MICROPASOS_TB6600 * RATIO_M3_DEFECTO)

#define CORRIENTE_TB6600_DEFECTO    1.91f
#define FACTOR_VOLTAJE_K_DEFECTO    18.857f

#define INA228_SHUNT_MOHM           15.0f
#define INA228_MAX_CURRENT_A        10.0f
#define INA228_SHUNT_VMAX_MV        150.0f
#define INA228_FONDO_ESCALA_A       (0.16384f / (INA228_SHUNT_MOHM / 1000.0f))
#define INA228_TEMP_MAX_C           125.0f
#define INA228_TEMP_MIN_C           -40.0f

#define PPR_ENCODER_DEFECTO         1000
#define RATIO_DISCO_DEFECTO         1.0f
#define FILTRO_ENCODER_DEFECTO      0

#define CUENTAS_POR_PULSO_PCNT      2
#define CUENTAS_POR_PULSO_ISR       1

// ============================================================================
// LÍMITES ANGULARES Y VELOCIDADES
// ============================================================================
#define AZIMUT_MIN_DEFECTO          0.0f
#define AZIMUT_MAX_DEFECTO          360.0f
#define ELEVACION_MIN_DEFECTO       0.0f
#define ELEVACION_MAX_DEFECTO       90.0f

#define VELOCIDAD_C1_C2_MIN_DEFECTO 333
#define VELOCIDAD_C1_C2_MAX_DEFECTO 1000
#define VELOCIDAD_M3_M4_MIN_DEFECTO 2000
#define VELOCIDAD_M3_M4_MAX_DEFECTO 2500
#define VELOCIDAD_CALIBRACION       500

// ============================================================================
// BANDAS HF
// ============================================================================
#define NUM_BANDAS_HF               10
#define PUNTOS_POR_BANDA            20
#define NUM_PERFILES_CAL            5

// ============================================================================
// UMBRALES DE SEGURIDAD
// ============================================================================
#define UMBRAL_SOBRECORRIENTE_A     9.0f
#define TIEMPO_SOBRECORRIENTE_MS    500
#define TIEMPO_MIN_AVISO_SOBRECORRIENTE_MS  10000
#define UMBRAL_TEMP_ALTA_C          70.0f
#define TIEMPO_TEMP_ALTA_MS         5000
#define UMBRAL_ROE_VERDE            1.5f
#define UMBRAL_ROE_AMARILLO         2.5f
#define UMBRAL_BAT_MIN_V            21.0f
#define UMBRAL_BAT_MAX_V            25.6f

// ============================================================================
// UMBRALES DE VIENTO Y PARKING (v1.0.17)
// ============================================================================
#define WIND_DEFAULT_PARKING_KMH        60.0f
#define WIND_DEFAULT_DESPARKING_KMH     30.0f
#define WIND_DEFAULT_TOLERANCIA_DEG     15.0f
#define WIND_DEFAULT_CAOTICO_DEG        45.0f
#define WIND_DEFAULT_SALIDA_CAOTICO_DEG 20.0f

#define WIND_MIN_PARKING_KMH            10.0f
#define WIND_MAX_PARKING_KMH            150.0f
#define WIND_MIN_DESPARKING_KMH         5.0f
#define WIND_MIN_TOLERANCIA_DEG         5.0f
#define WIND_MAX_TOLERANCIA_DEG         45.0f

// ============================================================================
// TIEMPOS DE PARKING (v1.0.17)
// ============================================================================
#define PARKING_TIEMPO_SOSTENIDO_MS     60000UL
#define PARKING_TIEMPO_DESPARKING_MS    120000UL
#define PARKING_TIMEOUT_ENLACE_MS       60000UL
#define WATCHDOG_ESCLAVO_TIMEOUT_MS     2500UL
#define WATCHDOG_MAESTRO_TIMEOUT_MS     10000UL

// ============================================================================
// SENSOR DE VIENTO (v1.0.17)
// ============================================================================
#define WIND_MODBUS_ADDR_DEFECTO        0x01
#define WIND_SAMPLE_MS                  100
#define WIND_BUFFER_SIZE                3000
#define WIND_CONSOLIDADO_MS             10000
#define WIND_CONSOLIDADOS               30

// ============================================================================
// WIFI / RED
// ============================================================================
#define WIFI_SSID_DEFECTO           "CONTROLLER 9300 ARO/SAT"
#define WIFI_PASS_DEFECTO           "88888888"
#define WIFI_IP_MAESTRO             192, 168, 0, 4
#define WIFI_IP_ESCLAVO_DEFECTO     "192.168.0.5"
#define WIFI_MASCARA                255, 255, 255, 0
#define TIEMPO_ESPERA_STA_MS        15000
#define PUERTO_WEB_DEFECTO          80

#define CFG_RED_SSID                0
#define CFG_RED_PASS                1
#define CFG_RED_MASTER_IP           2
#define CFG_RED_PORT                3

#define WEB_USER_DEFECTO            "admin"
#define WEB_PASS_DEFECTO            "88888888"

// ============================================================================
// CLAVE AES POR DEFECTO
// ============================================================================
const uint8_t CLAVE_AES_DEFECTO[32] PROGMEM = {
    0x6b, 0xd8, 0x8d, 0xfc, 0x43, 0xe9, 0x67, 0x8b,
    0x01, 0x48, 0xf5, 0x7c, 0xfb, 0xdf, 0x13, 0xea,
    0x5b, 0x55, 0xda, 0xd6, 0x1e, 0x25, 0x80, 0x8d,
    0xe4, 0x76, 0xed, 0x97, 0xbc, 0x58, 0xe6, 0xb6
};

// ============================================================================
// UTILIDADES INLINE
// ============================================================================
static inline float constrainFloat(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static inline int64_t constrainInt64(int64_t v, int64_t lo, int64_t hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static inline float normalizarAngulo360(float grados) {
    grados = fmodf(grados, 360.0f);
    if (grados < 0.0f) grados += 360.0f;
    return grados;
}

static inline float diferenciaCircularDeg(float a, float b) {
    float d = fabsf(normalizarAngulo360(a) - normalizarAngulo360(b));
    if (d > 180.0f) d = 360.0f - d;
    return d;
}

// ============================================================================
// VERIFICACIONES DE COMPILACIÓN
// ============================================================================
static_assert(sizeof(PayloadComando) <= TAMANO_PAYLOAD_MAX,
              "PayloadComando excede TAMANO_PAYLOAD_MAX");
static_assert(sizeof(PayloadTramaA) <= TAMANO_PAYLOAD_MAX,
              "PayloadTramaA excede TAMANO_PAYLOAD_MAX");
static_assert(sizeof(PayloadTramaB) <= TAMANO_PAYLOAD_MAX,
              "PayloadTramaB excede TAMANO_PAYLOAD_MAX");
static_assert(sizeof(PayloadCalibracion) <= TAMANO_PAYLOAD_MAX,
              "PayloadCalibracion excede TAMANO_PAYLOAD_MAX");
static_assert(sizeof(PayloadReleMap) <= TAMANO_PAYLOAD_MAX,
              "PayloadReleMap excede TAMANO_PAYLOAD_MAX");
static_assert(sizeof(PayloadConfigAck) <= TAMANO_PAYLOAD_MAX,
              "PayloadConfigAck excede TAMANO_PAYLOAD_MAX");
static_assert(sizeof(PayloadMotorConfig) <= TAMANO_PAYLOAD_MAX,
              "PayloadMotorConfig excede TAMANO_PAYLOAD_MAX");
static_assert(sizeof(PayloadEncoderConfig) <= TAMANO_PAYLOAD_MAX,
              "PayloadEncoderConfig excede TAMANO_PAYLOAD_MAX");
static_assert(sizeof(PayloadMotorConfigCompleta) <= TAMANO_PAYLOAD_MAX,
              "PayloadMotorConfigCompleta excede TAMANO_PAYLOAD_MAX");
static_assert(sizeof(PayloadEncoderConfigCompleta) <= TAMANO_PAYLOAD_MAX,
              "PayloadEncoderConfigCompleta excede TAMANO_PAYLOAD_MAX");
static_assert(sizeof(PayloadWindStatus) <= TAMANO_PAYLOAD_MAX,
              "PayloadWindStatus excede TAMANO_PAYLOAD_MAX");

#endif // PROTOCOLO_9300_H
