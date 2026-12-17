// ============================================================================
// CONTROLLER 9300 ARO/SAT - DEFINICIÓN DE PAYLOADS (Payload.h)
// Fichero: Payload.h
// Versión: 1.0.20
// Autor: EA2EBK
// Fecha: Diciembre 2026
// ============================================================================
// Este fichero contiene todos los structs que viajan por el enlace UDP
// cifrado entre Maestro y Esclavo, junto con sus static_assert de tamaño.
//
// CAMBIOS v1.0.20
// --------------
//  · PayloadComando mantiene 43 B. En CMD_HOMING, paramByte identifica el eje:
//    1=C1, 2=C2, 3=M3 (azimut), 4=M4 (elevación).
// ============================================================================
// CAMBIOS v1.0.18 (respecto a v1.0.17)
// ------------------------------------
//  · PayloadTramaA: se añade el campo perfilActivo (0-4, Perfil 1-5)
//    reutilizando un byte del array reservado[4], que pasa a reservado[3].
//    El tamaño total sigue siendo 119 B.
//  · PayloadTramaB: se añaden dia, mes y anio para que el Maestro pueda
//    mostrar la fecha completa del GPS. El tamaño pasa de 20 B a 24 B.
//  · Se actualizan los static_assert correspondientes.
//  · Sin cambios en PayloadComando (43 B) ni en el resto de structs.
// ============================================================================
// CAMBIOS v1.0.17 (heredados)
// ---------------------------
//  · flags_sistema pasa de uint32_t a uint64_t.
//  · PayloadTramaA ampliado con viento, parking y calefactor. Se elimina
//    tipo_alimentacion (obsoleto desde v1.0.16).
//  · Nuevo struct PayloadWindStatus (13 B) para CMD_GET_WIND_STATUS.
// ============================================================================

#ifndef PAYLOAD_9300_H
#define PAYLOAD_9300_H

#include <Arduino.h>
#include <stdint.h>
#include "Antenas.h"   // Para MAX_ANTENAS en PayloadReleMap

// ============================================================================
// PAYLOAD DE COMANDO (Maestro -> Esclavo)
// ============================================================================
// 43 B. Sin cambios desde v1.0.15.
typedef struct __attribute__((packed)) {
    uint32_t nonce;
    uint32_t hashClave;
    uint8_t  codigoComando;
    uint8_t  paramByte;         // CMD_HOMING: 1=C1, 2=C2, 3=M3, 4=M4
    uint8_t  modoAntena;
    uint64_t frecuencia;        // Hz, hasta 47 GHz
    int64_t  valor1;
    int64_t  valor2;
    float    anguloAzimut;
    float    anguloElevacion;
} PayloadComando;

// ============================================================================
// PAYLOAD TRAMA A (Esclavo -> Maestro, telemetría principal)
// ============================================================================
// 119 B (sin cambios en v1.0.18, solo reorganización interna).
typedef struct __attribute__((packed)) {
    uint8_t  idTrama;
    uint8_t  estado_motor;
    uint64_t flags_sistema;     // 64 bits: 32 originales + 9 viento/parking

    // Orientación
    float    angulo_brujula;
    float    angulo_elevacion;

    // Posiciones de los 4 ejes (cuentas de encoder de eje)
    int64_t  pos_C1_eje;
    int64_t  pos_C2_eje;
    int64_t  pos_M3_eje;
    int64_t  pos_M4_eje;

    // RF
    float    roe;
    float    potencia;

    // INA228 (alimentación general)
    float    ina_voltaje_bus;
    float    ina_corriente;
    float    ina_potencia;
    float    ina_temp;
    uint8_t  ina_valido;

    // Clima
    float    temp;
    float    humedad;
    float    presion;

    // Antena / banda
    uint8_t  antenaActiva;
    uint8_t  bandaActiva;

    // Cuentas por vuelta de los 4 encoders de eje (para calcular grados)
    uint32_t cuentasPorVueltaC1;
    uint32_t cuentasPorVueltaC2;
    uint32_t cuentasPorVueltaM3;
    uint32_t cuentasPorVueltaM4;

    // --- v1.0.17: viento y parking ---
    uint16_t wind_speed_kmh_x10;  // 0.0 .. 108.0 km/h (×10)
    uint16_t wind_dir_deg_x10;    // 0.0 .. 360.0° (×10)
    uint8_t  wind_bearing;        // 0..15 (N, NNE, ...)
    uint8_t  wind_beaufort;       // 0..12
    uint8_t  wind_valid;          // 1 = datos frescos (<5 s)
    uint8_t  parking_state;       // 0=IDLE, 1=ACTIVO, 2=FORZADO
    uint8_t  parking_motivo;      // 0=nada, 1=viento, 2=enlace, 3=forzado
    uint8_t  heat_on;             // 0/1 (calefactor del sensor de viento)

    // --- v1.0.18: perfil activo ---
    uint8_t  perfilActivo;        // 0..4 (Perfil 1..5)
    uint8_t  reservado[3];        // futuras ampliaciones
} PayloadTramaA;

// ============================================================================
// PAYLOAD TRAMA B (Esclavo -> Maestro, GPS)
// ============================================================================
// 24 B (antes 20 B). Se añaden dia, mes y anio.
typedef struct __attribute__((packed)) {
    uint8_t  idTrama;
    uint8_t  gps_fix_valido;
    uint8_t  sat_usados;
    uint8_t  sat_total;
    float    latitud;
    float    longitud;
    float    altitud;
    uint32_t hora_utc;      // segundos desde medianoche (0..86399)
    uint8_t  dia;           // 1..31  (0 si la fecha no es válida)
    uint8_t  mes;           // 1..12  (0 si la fecha no es válida)
    uint16_t anio;          // 2026, etc. (0 si la fecha no es válida)
} PayloadTramaB;

// ============================================================================
// PAYLOAD CALIBRACIÓN (Esclavo -> Maestro)
// ============================================================================
// 20 B. Sin cambios desde v1.0.15.
typedef struct __attribute__((packed)) {
    uint8_t  idTrama;
    uint8_t  banda;
    uint8_t  punto;
    uint8_t  reservado;
    int64_t  pulsoC1;
    int64_t  pulsoC2;
} PayloadCalibracion;

// ============================================================================
// PAYLOAD MAPA DE RELÉS (bidireccional)
// ============================================================================
// 13 B. Sin cambios.
typedef struct __attribute__((packed)) {
    uint8_t  idTrama;
    uint8_t  antenaActiva;
    uint8_t  releMap[MAX_ANTENAS];
} PayloadReleMap;

// ============================================================================
// PAYLOAD ACK CONFIG (Esclavo -> Maestro)
// ============================================================================
// 5 B. Sin cambios.
typedef struct __attribute__((packed)) {
    uint8_t  idTrama;
    uint8_t  comando;
    uint8_t  estado;
    uint16_t detalle;
} PayloadConfigAck;

// ============================================================================
// PAYLOAD CONFIG MOTOR (Maestro -> Esclavo)
// ============================================================================
// 16 B. Sin cambios.
typedef struct __attribute__((packed)) {
    uint8_t  idMotor;
    uint8_t  indiceParam;
    uint8_t  offset;
    uint8_t  reservado;
    float    valorFloat;
    int64_t  valorInt;
} PayloadMotorConfig;

// ============================================================================
// PAYLOAD CONFIG ENCODER (Maestro -> Esclavo)
// ============================================================================
// 16 B. Sin cambios.
typedef struct __attribute__((packed)) {
    uint8_t  idEncoder;
    uint8_t  indiceParam;
    uint8_t  offset;
    uint8_t  reservado;
    float    valorFloat;
    int64_t  valorInt;
} PayloadEncoderConfig;

// ============================================================================
// MOTOR CONFIG (parte de PayloadMotorConfigCompleta)
// ============================================================================
// 23 B. Sin cambios.
typedef struct __attribute__((packed)) {
    uint16_t ratio;
    uint8_t  micropasos;
    uint16_t pasosPorVueltaMotor;
    int64_t  backlash;
    uint16_t velocidadMin;
    uint16_t velocidadMax;
    float    corrienteTB6600;
    uint8_t  invertirDireccion;
    uint8_t  habilitado;
} MotorConfig;

typedef struct __attribute__((packed)) {
    uint8_t     idTrama;
    uint8_t     reservado[3];
    MotorConfig motores[4];
} PayloadMotorConfigCompleta;   // 96 B

// ============================================================================
// ENCODER CONFIG (parte de PayloadEncoderConfigCompleta)
// ============================================================================
// 9 B. Sin cambios.
typedef struct __attribute__((packed)) {
    uint16_t ppr;
    float    ratioDisco;
    uint8_t  invertir;
    uint8_t  filtro;
    uint8_t  habilitado;
} EncoderConfig;

typedef struct __attribute__((packed)) {
    uint8_t       idTrama;
    uint8_t       reservado[3];
    EncoderConfig encoders[8];
} PayloadEncoderConfigCompleta; // 76 B

// ============================================================================
// PAYLOAD WIND STATUS (Esclavo -> Maestro, respuesta a CMD_GET_WIND_STATUS)
// ============================================================================
// 13 B. Sin cambios.
typedef struct __attribute__((packed)) {
    uint8_t  idTrama;
    uint8_t  wind_valid;
    uint16_t wind_speed_kmh_x10;
    uint16_t wind_dir_deg_x10;
    uint8_t  wind_bearing;
    uint8_t  parking_state;
    uint8_t  parking_motivo;
    uint16_t wind_limit_kmh;
    uint8_t  reservado[2];
} PayloadWindStatus;

// ============================================================================
// VERIFICACIONES DE COMPILACIÓN
// ============================================================================
static_assert(sizeof(PayloadComando) == 43,
              "PayloadComando debe medir 43 bytes");
static_assert(sizeof(PayloadTramaA) == 119,
              "PayloadTramaA debe medir 119 bytes (v1.0.18)");
static_assert(sizeof(PayloadTramaB) == 24,
              "PayloadTramaB debe medir 24 bytes (v1.0.18: +dia/mes/anio)");
static_assert(sizeof(PayloadCalibracion) == 20,
              "PayloadCalibracion debe medir 20 bytes");
static_assert(sizeof(PayloadReleMap) == 13,
              "PayloadReleMap debe medir 13 bytes");
static_assert(sizeof(PayloadConfigAck) == 5,
              "PayloadConfigAck debe medir 5 bytes");
static_assert(sizeof(PayloadMotorConfig) == 16,
              "PayloadMotorConfig debe medir 16 bytes");
static_assert(sizeof(PayloadEncoderConfig) == 16,
              "PayloadEncoderConfig debe medir 16 bytes");
static_assert(sizeof(MotorConfig) == 23,
              "MotorConfig debe medir 23 bytes");
static_assert(sizeof(PayloadMotorConfigCompleta) == 96,
              "PayloadMotorConfigCompleta debe medir 96 bytes");
static_assert(sizeof(EncoderConfig) == 9,
              "EncoderConfig debe medir 9 bytes");
static_assert(sizeof(PayloadEncoderConfigCompleta) == 76,
              "PayloadEncoderConfigCompleta debe medir 76 bytes");
static_assert(sizeof(PayloadWindStatus) == 13,
              "PayloadWindStatus debe medir 13 bytes");

#endif // PAYLOAD_9300_H
