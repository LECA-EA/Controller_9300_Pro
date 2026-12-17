// ============================================================================
// CONTROLLER 9300 ARO/SAT - PLAN DE BANDAS POR REGIÓN ITU (Bandplan.h)
// Fichero: Bandplan.h
// Versión: 1.0.20
// Autor: EA2EBK
// Fecha: Diciembre 2026
// ============================================================================
// CAMBIOS v1.0.18 - v1.0.19 - v1.0.20
// --------------
//  · Sin cambios funcionales. Sólo actualización de versión para unificar
//    el proyecto v1.0.20.
// ============================================================================
// Bandas añadidas.
//
// Banda de 4m en Región 1. En España, el CNAF (Orden TDF/732/2026) autoriza
// el uso secundario de 70.150 a 70.250 MHz. Se refleja este rango por ser
// el más amplio y actual para un país de la región 1.
//
// Banda de 1.25m (220 MHz). Primaria en Región 2 (ITU RR 5.303/5.304).
// En Región 1 NO está autorizada a nivel ITU (223-230 MHz es radiodifusión);
// solo algunos países la autorizan por excepción. Se incluye con el mismo
// rango que R2 para mantener el índice 16 común a las 3 regiones.
// US/Canadá: 222-225 MHz primaria. Algunos países también autorizan
// 219-220 MHz en secundario; se usa el rango primario por simplicidad.
// 1.25m (220 MHz): no autorizada a nivel ITU en Región 3, pero algunos
// países (Australia, Nueva Zelanda, India) tienen autorización nacional
// en 222-225 MHz. Mismo rango que R2 para mantener índice común.
// ============================================================================

#ifndef _BANDPLAN_H
#define _BANDPLAN_H

#include <Arduino.h>
#include <stdint.h>

// ============================================================================
// ESTRUCTURA DE BANDA
// ============================================================================
typedef struct {
    const char* nombre;       // "80m", "2m", "70cm", "CB"...
    uint64_t    fMin;         // Hz
    uint64_t    fMax;         // Hz
    uint8_t     region;       // 1, 2, 3
    uint8_t     hf;           // 1 = usada por spline del aro (3-30 MHz)
    uint8_t     seleccionable;// 1 = el usuario puede elegirla
    uint8_t     prioridad;    // orden en pantalla (menor = antes)
} Banda;

// ============================================================================
// MACROS DE CONVERSIÓN (64 bits para no desbordar MHz(47000) = 47e9)
// ============================================================================
#define kHz(x)  ((uint64_t)((uint64_t)(x) * 1000ULL))
#define MHz(x)  ((uint64_t)((uint64_t)(x) * 1000000ULL))

// ============================================================================
// REGIÓN 1 (Europa, África, Asia del Norte)
// ============================================================================

// --- MF (0.3 - 3 MHz) ---
#define FRQ_RNG_2200m_REGION1   { "2200m", kHz(135.7), kHz(137.8),  1, 0, 1, 0 }
#define FRQ_RNG_630m_REGION1    { "630m",  kHz(472),   kHz(479),    1, 0, 1, 1 }
#define FRQ_RNG_160m_REGION1    { "160m",  kHz(1810),  kHz(2000),   1, 0, 1, 2 }

// --- HF (3 - 30 MHz) — usadas por el spline del aro (hf=1) ---
#define FRQ_RNG_80m_REGION1     { "80m",   kHz(3500),   kHz(3800),   1, 1, 1, 3 }
#define FRQ_RNG_60m_REGION1     { "60m",   kHz(5351.5), kHz(5366.5), 1, 1, 1, 4 }
#define FRQ_RNG_40m_REGION1     { "40m",   kHz(7000),   kHz(7200),   1, 1, 1, 5 }
#define FRQ_RNG_30m_REGION1     { "30m",   kHz(10100),  kHz(10150),  1, 1, 1, 6 }
#define FRQ_RNG_20m_REGION1     { "20m",   kHz(14000),  kHz(14350),  1, 1, 1, 7 }
#define FRQ_RNG_17m_REGION1     { "17m",   kHz(18068),  kHz(18168),  1, 1, 1, 8 }
#define FRQ_RNG_15m_REGION1     { "15m",   kHz(21000),  kHz(21450),  1, 1, 1, 9 }
#define FRQ_RNG_12m_REGION1     { "12m",   kHz(24890),  kHz(24990),  1, 1, 1, 10 }
#define FRQ_RNG_CB_REGION1      { "CB",    kHz(26965),  kHz(27405),  1, 1, 1, 11 }
#define FRQ_RNG_10m_REGION1     { "10m",   kHz(28000),  kHz(29700),  1, 1, 1, 12 }

// --- VHF (30 - 300 MHz) ---
#define FRQ_RNG_6m_REGION1      { "6m",    MHz(50),     MHz(52),     1, 0, 1, 13 }
#define FRQ_RNG_4m_REGION1      { "4m",    kHz(70150),  kHz(70250),  1, 0, 1, 14 }
#define FRQ_RNG_2m_REGION1      { "2m",    MHz(144),    MHz(146),    1, 0, 1, 15 }
#define FRQ_RNG_1_25m_REGION1   { "1.25m", MHz(222),    MHz(225),    1, 0, 1, 16 }

// --- UHF (300 MHz - 3 GHz) ---
#define FRQ_RNG_70cm_REGION1    { "70cm",  MHz(430),    MHz(440),    1, 0, 1, 17 }
#define FRQ_RNG_23cm_REGION1    { "23cm",  MHz(1240),   MHz(1300),   1, 0, 1, 18 }
#define FRQ_RNG_13cm_REGION1    { "13cm",  MHz(2300),   MHz(2450),   1, 0, 1, 19 }

// --- SHF (3 GHz - 30 GHz) — centimétricas ---
#define FRQ_RNG_6cm_REGION1     { "6cm",   MHz(5650),   MHz(5850),   1, 0, 1, 20 }
#define FRQ_RNG_3cm_REGION1     { "3cm",   MHz(10000),  MHz(10500),  1, 0, 1, 21 }
#define FRQ_RNG_15mm_REGION1    { "15mm",  MHz(24000),  MHz(24250),  1, 0, 1, 22 }

// --- EHF (30 GHz - 300 GHz) — milimétricas ---
#define FRQ_RNG_6mm_REGION1     { "6mm",   MHz(47000),  MHz(47200),  1, 0, 1, 23 }

// ============================================================================
// REGIÓN 2 (Américas)
// ============================================================================

#define FRQ_RNG_2200m_REGION2   { "2200m", kHz(135.7), kHz(137.8),  2, 0, 1, 0 }
#define FRQ_RNG_630m_REGION2    { "630m",  kHz(472),   kHz(479),    2, 0, 1, 1 }
#define FRQ_RNG_160m_REGION2    { "160m",  kHz(1800),  kHz(2000),   2, 0, 1, 2 }

#define FRQ_RNG_80m_REGION2     { "80m",   kHz(3500),   kHz(4000),   2, 1, 1, 3 }
#define FRQ_RNG_60m_REGION2     { "60m",   kHz(5330.5), kHz(5406.5), 2, 1, 1, 4 }
#define FRQ_RNG_40m_REGION2     { "40m",   kHz(7000),   kHz(7300),   2, 1, 1, 5 }
#define FRQ_RNG_30m_REGION2     { "30m",   kHz(10100),  kHz(10150),  2, 1, 1, 6 }
#define FRQ_RNG_20m_REGION2     { "20m",   kHz(14000),  kHz(14350),  2, 1, 1, 7 }
#define FRQ_RNG_17m_REGION2     { "17m",   kHz(18068),  kHz(18168),  2, 1, 1, 8 }
#define FRQ_RNG_15m_REGION2     { "15m",   kHz(21000),  kHz(21450),  2, 1, 1, 9 }
#define FRQ_RNG_12m_REGION2     { "12m",   kHz(24890),  kHz(24990),  2, 1, 1, 10 }
#define FRQ_RNG_CB_REGION2      { "CB",    kHz(26965),  kHz(27405),  2, 1, 1, 11 }
#define FRQ_RNG_10m_REGION2     { "10m",   kHz(28000),  kHz(29700),  2, 1, 1, 12 }

#define FRQ_RNG_6m_REGION2      { "6m",    MHz(50),     MHz(54),     2, 0, 1, 13 }
#define FRQ_RNG_4m_REGION2      { "4m",    kHz(70000),  kHz(70500),  2, 0, 1, 14 }
#define FRQ_RNG_2m_REGION2      { "2m",    MHz(144),    MHz(148),    2, 0, 1, 15 }
#define FRQ_RNG_1_25m_REGION2   { "1.25m", MHz(222),    MHz(225),    2, 0, 1, 16 }

#define FRQ_RNG_70cm_REGION2    { "70cm",  MHz(420),    MHz(450),    2, 0, 1, 17 }
#define FRQ_RNG_23cm_REGION2    { "23cm",  MHz(1240),   MHz(1300),   2, 0, 1, 18 }
#define FRQ_RNG_13cm_REGION2    { "13cm",  MHz(2300),   MHz(2450),   2, 0, 1, 19 }
#define FRQ_RNG_6cm_REGION2     { "6cm",   MHz(5650),   MHz(5925),   2, 0, 1, 20 }
#define FRQ_RNG_3cm_REGION2     { "3cm",   MHz(10000),  MHz(10500),  2, 0, 1, 21 }
#define FRQ_RNG_15mm_REGION2    { "15mm",  MHz(24000),  MHz(24250),  2, 0, 1, 22 }
#define FRQ_RNG_6mm_REGION2     { "6mm",   MHz(47000),  MHz(47200),  2, 0, 1, 23 }

// ============================================================================
// REGIÓN 3 (Asia-Pacífico)
// ============================================================================

#define FRQ_RNG_2200m_REGION3   { "2200m", kHz(135.7), kHz(137.8),  3, 0, 1, 0 }
#define FRQ_RNG_630m_REGION3    { "630m",  kHz(472),   kHz(479),    3, 0, 1, 1 }
#define FRQ_RNG_160m_REGION3    { "160m",  kHz(1810),  kHz(2000),   3, 0, 1, 2 }

#define FRQ_RNG_80m_REGION3     { "80m",   kHz(3500),   kHz(3900),   3, 1, 1, 3 }
#define FRQ_RNG_60m_REGION3     { "60m",   kHz(5351.5), kHz(5366.5), 3, 1, 1, 4 }
#define FRQ_RNG_40m_REGION3     { "40m",   kHz(7000),   kHz(7200),   3, 1, 1, 5 }
#define FRQ_RNG_30m_REGION3     { "30m",   kHz(10100),  kHz(10150),  3, 1, 1, 6 }
#define FRQ_RNG_20m_REGION3     { "20m",   kHz(14000),  kHz(14350),  3, 1, 1, 7 }
#define FRQ_RNG_17m_REGION3     { "17m",   kHz(18068),  kHz(18168),  3, 1, 1, 8 }
#define FRQ_RNG_15m_REGION3     { "15m",   kHz(21000),  kHz(21450),  3, 1, 1, 9 }
#define FRQ_RNG_12m_REGION3     { "12m",   kHz(24890),  kHz(24990),  3, 1, 1, 10 }
#define FRQ_RNG_CB_REGION3      { "CB",    kHz(26965),  kHz(27405),  3, 1, 1, 11 }
#define FRQ_RNG_10m_REGION3     { "10m",   kHz(28000),  kHz(29700),  3, 1, 1, 12 }

#define FRQ_RNG_6m_REGION3      { "6m",    MHz(50),     MHz(54),     3, 0, 1, 13 }
#define FRQ_RNG_4m_REGION3      { "4m",    kHz(70000),  kHz(70500),  3, 0, 1, 14 }
#define FRQ_RNG_2m_REGION3      { "2m",    MHz(144),    MHz(148),    3, 0, 1, 15 }
#define FRQ_RNG_1_25m_REGION3   { "1.25m", MHz(222),    MHz(225),    3, 0, 1, 16 }

#define FRQ_RNG_70cm_REGION3    { "70cm",  MHz(430),    MHz(440),    3, 0, 1, 17 }
#define FRQ_RNG_23cm_REGION3    { "23cm",  MHz(1240),   MHz(1300),   3, 0, 1, 18 }
#define FRQ_RNG_13cm_REGION3    { "13cm",  MHz(2300),   MHz(2450),   3, 0, 1, 19 }
#define FRQ_RNG_6cm_REGION3     { "6cm",   MHz(5650),   MHz(5850),   3, 0, 1, 20 }
#define FRQ_RNG_3cm_REGION3     { "3cm",   MHz(10000),  MHz(10500),  3, 0, 1, 21 }
#define FRQ_RNG_15mm_REGION3    { "15mm",  MHz(24000),  MHz(24250),  3, 0, 1, 22 }
#define FRQ_RNG_6mm_REGION3     { "6mm",   MHz(47000),  MHz(47200),  3, 0, 1, 23 }

// ============================================================================
// ARRAYS POR REGIÓN
// ============================================================================

#if REGION_ITU_ACTIVA == 1
    #define BANDAS_TODAS_LISTA { \
        FRQ_RNG_2200m_REGION1, FRQ_RNG_630m_REGION1, FRQ_RNG_160m_REGION1, \
        FRQ_RNG_80m_REGION1, FRQ_RNG_60m_REGION1, FRQ_RNG_40m_REGION1, \
        FRQ_RNG_30m_REGION1, FRQ_RNG_20m_REGION1, FRQ_RNG_17m_REGION1, \
        FRQ_RNG_15m_REGION1, FRQ_RNG_12m_REGION1, FRQ_RNG_CB_REGION1, \
        FRQ_RNG_10m_REGION1, FRQ_RNG_6m_REGION1, FRQ_RNG_4m_REGION1, \
        FRQ_RNG_2m_REGION1, FRQ_RNG_1_25m_REGION1, FRQ_RNG_70cm_REGION1, \
        FRQ_RNG_23cm_REGION1, FRQ_RNG_13cm_REGION1, FRQ_RNG_6cm_REGION1, \
        FRQ_RNG_3cm_REGION1, FRQ_RNG_15mm_REGION1, FRQ_RNG_6mm_REGION1 \
    }
    #define BANDAS_HF_ACTIVAS_LISTA { \
        FRQ_RNG_80m_REGION1, FRQ_RNG_60m_REGION1, FRQ_RNG_40m_REGION1, \
        FRQ_RNG_30m_REGION1, FRQ_RNG_20m_REGION1, FRQ_RNG_17m_REGION1, \
        FRQ_RNG_15m_REGION1, FRQ_RNG_12m_REGION1, FRQ_RNG_CB_REGION1, \
        FRQ_RNG_10m_REGION1 \
    }
#elif REGION_ITU_ACTIVA == 2
    #define BANDAS_TODAS_LISTA { \
        FRQ_RNG_2200m_REGION2, FRQ_RNG_630m_REGION2, FRQ_RNG_160m_REGION2, \
        FRQ_RNG_80m_REGION2, FRQ_RNG_60m_REGION2, FRQ_RNG_40m_REGION2, \
        FRQ_RNG_30m_REGION2, FRQ_RNG_20m_REGION2, FRQ_RNG_17m_REGION2, \
        FRQ_RNG_15m_REGION2, FRQ_RNG_12m_REGION2, FRQ_RNG_CB_REGION2, \
        FRQ_RNG_10m_REGION2, FRQ_RNG_6m_REGION2, FRQ_RNG_4m_REGION2, \
        FRQ_RNG_2m_REGION2, FRQ_RNG_1_25m_REGION2, FRQ_RNG_70cm_REGION2, \
        FRQ_RNG_23cm_REGION2, FRQ_RNG_13cm_REGION2, FRQ_RNG_6cm_REGION2, \
        FRQ_RNG_3cm_REGION2, FRQ_RNG_15mm_REGION2, FRQ_RNG_6mm_REGION2 \
    }
    #define BANDAS_HF_ACTIVAS_LISTA { \
        FRQ_RNG_80m_REGION2, FRQ_RNG_60m_REGION2, FRQ_RNG_40m_REGION2, \
        FRQ_RNG_30m_REGION2, FRQ_RNG_20m_REGION2, FRQ_RNG_17m_REGION2, \
        FRQ_RNG_15m_REGION2, FRQ_RNG_12m_REGION2, FRQ_RNG_CB_REGION2, \
        FRQ_RNG_10m_REGION2 \
    }
#elif REGION_ITU_ACTIVA == 3
    #define BANDAS_TODAS_LISTA { \
        FRQ_RNG_2200m_REGION3, FRQ_RNG_630m_REGION3, FRQ_RNG_160m_REGION3, \
        FRQ_RNG_80m_REGION3, FRQ_RNG_60m_REGION3, FRQ_RNG_40m_REGION3, \
        FRQ_RNG_30m_REGION3, FRQ_RNG_20m_REGION3, FRQ_RNG_17m_REGION3, \
        FRQ_RNG_15m_REGION3, FRQ_RNG_12m_REGION3, FRQ_RNG_CB_REGION3, \
        FRQ_RNG_10m_REGION3, FRQ_RNG_6m_REGION3, FRQ_RNG_4m_REGION3, \
        FRQ_RNG_2m_REGION3, FRQ_RNG_1_25m_REGION3, FRQ_RNG_70cm_REGION3, \
        FRQ_RNG_23cm_REGION3, FRQ_RNG_13cm_REGION3, FRQ_RNG_6cm_REGION3, \
        FRQ_RNG_3cm_REGION3, FRQ_RNG_15mm_REGION3, FRQ_RNG_6mm_REGION3 \
    }
    #define BANDAS_HF_ACTIVAS_LISTA { \
        FRQ_RNG_80m_REGION3, FRQ_RNG_60m_REGION3, FRQ_RNG_40m_REGION3, \
        FRQ_RNG_30m_REGION3, FRQ_RNG_20m_REGION3, FRQ_RNG_17m_REGION3, \
        FRQ_RNG_15m_REGION3, FRQ_RNG_12m_REGION3, FRQ_RNG_CB_REGION3, \
        FRQ_RNG_10m_REGION3 \
    }
#else
    #error "REGION_ITU_ACTIVA debe ser 1, 2 o 3"
#endif

// Array completo (24 bandas) para visualización en el Maestro
const Banda BANDAS_TODAS[] = BANDAS_TODAS_LISTA;
const uint8_t NUM_BANDAS_TOTALES = sizeof(BANDAS_TODAS) / sizeof(Banda);

// Array solo HF (10 bandas) para el spline del aro
const Banda BANDAS_HF_ACTIVAS[] = BANDAS_HF_ACTIVAS_LISTA;
const uint8_t NUM_BANDAS_HF_ACTIVAS = sizeof(BANDAS_HF_ACTIVAS) / sizeof(Banda);

static_assert(sizeof(BANDAS_TODAS) / sizeof(Banda) == 24,
              "BANDAS_TODAS debe tener 24 bandas (indices 0..23)");

// ============================================================================
// FUNCIONES INLINE DE BÚSQUEDA
// ============================================================================

// Devuelve el índice de banda (0..23) que contiene la frecuencia, o -1.
static inline int8_t bandaPorFrecuencia(uint64_t hz) {
    for (uint8_t i = 0; i < NUM_BANDAS_TOTALES; i++) {
        if (hz >= BANDAS_TODAS[i].fMin && hz <= BANDAS_TODAS[i].fMax) return (int8_t)i;
    }
    return -1;
}

// Devuelve el nombre de la banda que contiene la frecuencia, o "?".
static inline const char* nombreBandaPorFrecuencia(uint64_t hz) {
    int8_t idx = bandaPorFrecuencia(hz);
    return (idx < 0) ? "?" : BANDAS_TODAS[idx].nombre;
}

// Devuelve el índice de banda HF (0..9) que contiene la frecuencia, o -1.
static inline int8_t bandaHFPorFrecuencia(uint64_t hz) {
    for (uint8_t i = 0; i < NUM_BANDAS_HF_ACTIVAS; i++) {
        if (hz >= BANDAS_HF_ACTIVAS[i].fMin && hz <= BANDAS_HF_ACTIVAS[i].fMax) return (int8_t)i;
    }
    return -1;
}

#endif // _BANDPLAN_H
