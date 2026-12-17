// ============================================================================
// CONTROLLER 9300 ARO/SAT - GESTIÓN DE ANTENAS (Antenas.h)
// Fichero: Antenas.h
// Versión: 1.0.20
// Autor: EA2EBK
// Fecha: Diciembre 2026
// ============================================================================
// CAMBIOS v1.0.18 - v1.0.19 - v1.0.20
// --------------
//  · Sin cambios funcionales. Sólo actualización de versión para unificar
//    el proyecto v1.0.20.
// ============================================================================

#ifndef ANTENAS_H
#define ANTENAS_H

#include <Arduino.h>
#include <stdint.h>
#include <string.h>

// ============================================================================
// CONSTANTES
// ============================================================================
#define MAX_ANTENAS             11       // ANT 0 ... ANT 10
#define MAX_BANDAS              24       // total de bandas del plan (MF→EHF, incluye 4m,
					 //  1.25m y EHF hasta los 47 GHz)
#define MAX_NOMBRE_ANTENA       32       // 31 chars + '\0'

static_assert(MAX_BANDAS <= 32,
              "MAX_BANDAS excede uint32_t: bandasActivas no puede representarlo");
static_assert(MAX_ANTENAS <= 255,
              "MAX_ANTENAS excede uint8_t: antenaActiva no puede representarlo");

// Máscara de motores
#define MOTOR_C1                (1u << 0)
#define MOTOR_C2                (1u << 1)
#define MOTOR_M3                (1u << 2)
#define MOTOR_M4                (1u << 3)

// Número de antenas fijas (ANT 0..3)
#define NUM_ANTENAS_FIJAS       4

// ============================================================================
// TIPOS DE ANTENA
// ============================================================================
typedef enum : uint8_t {
    TIPO_ANTENA_ARO            = 0,
    TIPO_ANTENA_DIPOLO         = 1,
    TIPO_ANTENA_YAGI           = 2,
    TIPO_ANTENA_VERTICAL       = 3,
    TIPO_ANTENA_PARABOLICA     = 4,
    TIPO_ANTENA_HELICOIDAL     = 5,
    TIPO_ANTENA_DIPOLO_TRAMPAS = 6,
    TIPO_ANTENA_OTRA           = 7
} TipoAntena;

// ============================================================================
// ESTRUCTURA DE ANTENA
// ============================================================================
typedef struct __attribute__((packed)) {
    char     nombreCustom[MAX_NOMBRE_ANTENA]; // Nombre editable (31 chars + '\0')
    uint8_t  tipo;                            // TipoAntena
    uint8_t  motores;                         // Máscara MOTOR_*
    uint32_t bandasActivas;                   // Bitmask 24 bits (banda 0..23)
    uint8_t  fija;                            // 1 = ANT 0..3 (tipo/motores/nombre fijos)
} Antena;

static_assert(sizeof(Antena) == (MAX_NOMBRE_ANTENA + 1 + 1 + 4 + 1),
              "Antena cambió de tamaño: NVS quedaría incompatible");

// ============================================================================
// VARIABLES GLOBALES (en NVS)
// ============================================================================
extern Antena  antenas[MAX_ANTENAS];
extern uint8_t antenaActiva;       // 0..10
extern uint8_t bandaActiva;        // 0..23 (la manda el CAT)

// ============================================================================
// TABLA DE ANTENAS POR DEFECTO (ANT 0..3 fijas)
// ============================================================================
// ANT 0 = Aro HF       -> C1, C2, M3
// ANT 1 = Dipolo       -> M3
// ANT 2 = Yagi         -> M3, M4
// ANT 3 = Vertical     -> (ninguno)
// ANT 4..10            -> definibles por el usuario (por defecto sin motores)
// ============================================================================

// ============================================================================
// FUNCIONES INLINE DE CONSULTA
// ============================================================================

static inline bool bandaActivaEnAntena(uint8_t idAntena, uint8_t idxBanda) {
    if (idAntena >= MAX_ANTENAS || idxBanda >= MAX_BANDAS) return false;
    return (antenas[idAntena].bandasActivas & (1UL << idxBanda)) != 0;
}

static inline bool antenaTieneMotor(uint8_t idAntena, uint8_t motorMask) {
    if (idAntena >= MAX_ANTENAS) return false;
    return (antenas[idAntena].motores & motorMask) != 0;
}

static inline bool antenaPuedeRotar(uint8_t idAntena)     { return antenaTieneMotor(idAntena, MOTOR_M3); }
static inline bool antenaPuedeElevar(uint8_t idAntena)    { return antenaTieneMotor(idAntena, MOTOR_M4); }
static inline bool antenaPuedeSintonizar(uint8_t idAntena){ return antenaTieneMotor(idAntena, MOTOR_C1); }
static inline bool antenaPuedeAcoplar(uint8_t idAntena)   { return antenaTieneMotor(idAntena, MOTOR_C2); }
static inline bool antenaEsFija(uint8_t idAntena)         { return (idAntena < NUM_ANTENAS_FIJAS); }

static inline const char* nombreAntena(uint8_t idAntena) {
    static const char* NOMBRES_FIJOS[NUM_ANTENAS_FIJAS] = {
        "Aro HF", "Dipolo", "Yagi", "Vertical"
    };
    static char bufferInterno[MAX_NOMBRE_ANTENA];
    if (idAntena >= MAX_ANTENAS) return "?";
    if (idAntena < NUM_ANTENAS_FIJAS) return NOMBRES_FIJOS[idAntena];
    if (antenas[idAntena].nombreCustom[0] == '\0') return "Sin nombre";
    strncpy(bufferInterno, antenas[idAntena].nombreCustom, MAX_NOMBRE_ANTENA - 1);
    bufferInterno[MAX_NOMBRE_ANTENA - 1] = '\0';
    return bufferInterno;
}

// ============================================================================
// FUNCIONES INLINE DE MODIFICACIÓN
// ============================================================================

static inline bool setBandaEnAntena(uint8_t idAntena, uint8_t idxBanda, bool activa) {
    if (idAntena >= MAX_ANTENAS || idxBanda >= MAX_BANDAS) return false;
    if (activa) antenas[idAntena].bandasActivas |=  (1UL << idxBanda);
    else        antenas[idAntena].bandasActivas &= ~(1UL << idxBanda);
    return true;
}

static inline bool setMotoresAntena(uint8_t idAntena, uint8_t motorMask) {
    if (idAntena >= MAX_ANTENAS) return false;
    if (antenaEsFija(idAntena)) return false;
    antenas[idAntena].motores = motorMask;
    return true;
}

static inline bool setNombreAntena(uint8_t idAntena, const char* nombre) {
    if (idAntena >= MAX_ANTENAS || !nombre) return false;
    if (antenaEsFija(idAntena)) return false;

    char limpio[MAX_NOMBRE_ANTENA];
    size_t j = 0;
    for (size_t i = 0; nombre[i] != '\0' && j < MAX_NOMBRE_ANTENA - 1; i++) {
        unsigned char c = (unsigned char)nombre[i];
        if (c >= 0x20 && c <= 0x7E) limpio[j++] = (char)c;
    }
    limpio[j] = '\0';
    strncpy(antenas[idAntena].nombreCustom, limpio, MAX_NOMBRE_ANTENA - 1);
    antenas[idAntena].nombreCustom[MAX_NOMBRE_ANTENA - 1] = '\0';
    return true;
}

static inline bool setTipoAntena(uint8_t idAntena, uint8_t tipo) {
    if (idAntena >= MAX_ANTENAS) return false;
    if (antenaEsFija(idAntena)) return false;
    if (tipo > TIPO_ANTENA_OTRA) return false;
    antenas[idAntena].tipo = tipo;
    return true;
}

#endif // ANTENAS_H
