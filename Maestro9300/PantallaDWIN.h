// ============================================================================
// CONTROLLER 9300 ARO/SAT - MÓDULO PANTALLA HMI DWIN (PantallaDWIN.h)
// Fichero: PantallaDWIN.h
// Modelo: DMG80480C043_01WTC (4.3", 800x480 px horizontal, UART2 TTL 3.3V 115200)
// Versión: 1.0.20
// Autor: EA2EBK
// Fecha: Diciembre 2026
// ============================================================================
// CAMBIOS v1.0.20
// --------------
//  · Cuatro botones de homing independiente para C1, C2, M3 (azimut) y
//    M4 (elevación), en los VP 0x10F0..0x10F6.
//  · El antiguo botón de homing global 0x2004 queda obsoleto.
// ============================================================================
// CAMBIOS v1.0.19
// --------------
//  · Añadidos VP de estación (indicativo, país, región IARU y locator), modo
//    GPS/manual, estado y teclados alfanumérico y numérico desde 0x1400.
//  · Los teclados usan un VP de evento común por teclado y códigos de tecla
//    en el valor recibido; el mapa queda reservado hasta 0x14B8.
// ============================================================================
// CAMBIOS v1.0.18
// --------------
//  · Añadidos 24 VPs nuevos (respecto a v1.0.16):
//      Viento (5):       VP_TEXTO_VIENTO_VEL, _DIR, _GRADOS, VP_ICONO_VIENTO,
//                        VP_TEXTO_VIENTO_CAOTICO
//      Parking (6):      VP_TEXTO_PARKING, VP_ICONO_PARKING, VP_BOTON_PARKING,
//                        VP_BOTON_PARKING_ESTADO, VP_LIMITE_PARKING_KMH,
//                        VP_LIMITE_DESPARKING_KMH
//      Calefactor (2):   VP_ICONO_CALEFACTOR, VP_TEXTO_AUTOTUNE (heredado)
//      Sintonía (4):     VP_TEXTO_GRADOS_C1, VP_TEXTO_GRADOS_C2,
//                        VP_TEXTO_PULSOS_C1, VP_TEXTO_PULSOS_C2
//      Meteo (3):        VP_TEXTO_METEO_TEMP, _HUM, _HPA
//      Telemetría (4):   VP_TEXTO_ELEC_V, _A, _W, _TEMP
//      Fecha/Hora (3):   VP_TEXTO_FECHA, _HORA_MIN, _SEGUNDOS
//      Perfil (1):       VP_ICONO_PERFIL
//      Botones C1/C2 (4): VP_BOTON_C1_MAS, _MENOS, VP_BOTON_C2_MAS, _MENOS
//  · actualizarInterfaz() extendida para escribir todos los VPs nuevos.
//  · Nuevos helpers: iconoVientoDesdeVelocidad(), estadoBotonParking().
//  · static_assert de solapes actualizados (no se pisan).
// ============================================================================
// CAMBIOS v1.0.17 (heredados)
// ---------------------------
//  · VP_TEXTO_VIENTO, VP_ICONO_PARKING, VP_TEXTO_PARKING, VP_TEXTO_VIENTO_CAOTICO,
//    VP_ICONO_CALEFACTOR, VP_LIMITE_*, VP_BOTON_PARKING, VP_BOTON_GUARDAR_LIMITES,
//    VP_TEXTO_AUTOTUNE.
//  · actualizarInterfaz() lee los campos de viento/parking de PayloadTramaA.
// ============================================================================

#ifndef PANTALLA_DWIN_H
#define PANTALLA_DWIN_H

#include <Arduino.h>
#include "Protocolo9300.h"

// ============================================================================
// RESERVAS EN PALABRAS DE 16 BITS
// ============================================================================
#define VPW_U16               1
#define VPW_TXT_ANTENA       16
#define VPW_TXT_BANDA         8
#define VPW_TXT_DEGRADADO    20
#define VPW_TXT_ALARMA       16
#define VPW_TXT_AUTOTUNE     16
#define VPW_TXT_VIENTO       16
#define VPW_TXT_PARKING      16
#define VPW_TXT_VIENTO_CAOTICO 8
#define VPW_TXT_VIENTO_VEL    8
#define VPW_TXT_VIENTO_DIR    4
#define VPW_TXT_VIENTO_GRADOS 4
#define VPW_TXT_AZIMUT        8
#define VPW_TXT_ELEVACION     8
#define VPW_TXT_FRECUENCIA    8
#define VPW_TXT_ROE           6
#define VPW_TXT_POTENCIA      6
#define VPW_TXT_CLIMA        16
#define VPW_TXT_METEO         4
#define VPW_TXT_ELEC          4
#define VPW_TXT_FECHA         6
#define VPW_TXT_HORA          3
#define VPW_TXT_SEGUNDOS      2
#define VPW_TXT_SATELITES     6
#define VPW_TXT_GRADOS        4
#define VPW_TXT_PULSOS        6
#define VPW_TXT_C1_M3        16
#define VPW_TXT_C2_M4        16
#define VPW_TXT_BATERIA      10
#define VPW_TXT_GPS_POS      18
#define VPW_TXT_GPS_UTC       8
#define VPW_TXT_INA           6
#define VPW_TXT_INDICATIVO    8
#define VPW_TXT_PAIS         16
#define VPW_TXT_LOCATOR       5
#define VPW_TXT_CONFIG_ESTACION 16
#define VPW_TXT_TECLADO       32
#define VPW_TXT_TECLADO_NUM    4

// ============================================================================
// DIRECCIONES VP
// ============================================================================
// Cabecera
#define VP_ICONO_TX           0x1000
#define VP_ICONO_LINK         0x1002
#define VP_ICONO_PROTOCOLO    0x1004
#define VP_ICONO_MODO         0x1006
#define VP_ICONO_ALARMA       0x1008
#define VP_ANTENA_ACTIVA      0x100A
#define VP_BANDA_ACTIVA       0x100C
#define VP_ERROR_BANDA        0x100E
#define VP_ICONO_DEGRADADO    0x1010
#define VP_TEXTO_ANTENA       0x1020
#define VP_TEXTO_BANDA        0x1030
#define VP_TEXTO_DEGRADADO    0x1040
#define VP_TEXTO_ALARMA       0x1060
#define VP_TEXTO_AUTOTUNE     0x1080

// Viento y parking (cabecera)
#define VP_TEXTO_VIENTO          0x1090
#define VP_ICONO_PARKING         0x10A0
#define VP_TEXTO_PARKING         0x10B0
#define VP_LIMITE_PARKING_KMH    0x10C0
#define VP_LIMITE_DESPARKING_KMH 0x10C2
#define VP_LIMITE_TOLERANCIA_DEG 0x10C4
#define VP_BOTON_PARKING         0x10D0
#define VP_BOTON_GUARDAR_LIMITES 0x10D2
#define VP_ICONO_CALEFACTOR      0x10D4
#define VP_TEXTO_VIENTO_CAOTICO  0x10E0

// Botones C1+/C1-/C2+/C2- (nuevo v1.0.18)
#define VP_BOTON_C1_MAS          0x10E8
#define VP_BOTON_C1_MENOS        0x10EA
#define VP_BOTON_C2_MAS          0x10EC
#define VP_BOTON_C2_MENOS        0x10EE

// Homing individual (v1.0.20); cada botón envía el valor 1.
#define VP_BOTON_HOMING_C1       0x10F0
#define VP_BOTON_HOMING_C2       0x10F2
#define VP_BOTON_HOMING_M3       0x10F4
#define VP_BOTON_HOMING_M4       0x10F6

// Brújula y elevación
#define VP_AGUJA_AZIMUT       0x1100
#define VP_TEXTO_AZIMUT       0x1110
#define VP_BARRA_ELEVACION    0x1120
#define VP_TEXTO_ELEVACION    0x1130

// Viento (panel inferior, nuevo v1.0.18)
#define VP_TEXTO_VIENTO_VEL    0x1140
#define VP_TEXTO_VIENTO_DIR    0x1150
#define VP_TEXTO_VIENTO_GRADOS 0x1154
#define VP_ICONO_VIENTO        0x1158
#define VP_ICONO_PERFIL        0x115A

// RF, clima, satélites
#define VP_TEXTO_FRECUENCIA   0x1200
#define VP_TEXTO_ROE          0x1210
#define VP_COLOR_ROE          0x121C
#define VP_TEXTO_POTENCIA     0x1220
#define VP_TEXTO_CLIMA        0x1230
#define VP_TEXTO_SATELITES    0x1250

// Sintonía, acople, pulsos (nuevo v1.0.18)
#define VP_TEXTO_GRADOS_C1    0x1260
#define VP_TEXTO_GRADOS_C2    0x1264
#define VP_TEXTO_PULSOS_C1    0x1268
#define VP_TEXTO_PULSOS_C2    0x1274

// Meteorología (nuevo v1.0.18)
#define VP_TEXTO_METEO_TEMP   0x1280
#define VP_TEXTO_METEO_HUM    0x1284
#define VP_TEXTO_METEO_HPA    0x1288

// Telemetría eléctrica (nuevo v1.0.18)
#define VP_TEXTO_ELEC_V       0x1290
#define VP_TEXTO_ELEC_A       0x1294
#define VP_TEXTO_ELEC_W       0x1298
#define VP_TEXTO_ELEC_TEMP    0x129C

// Fecha y hora (nuevo v1.0.18)
#define VP_TEXTO_FECHA        0x12A0
#define VP_TEXTO_HORA_MIN     0x12AC
#define VP_TEXTO_SEGUNDOS     0x12B0

// Estado visual del botón APARCAR (nuevo v1.0.18)
#define VP_BOTON_PARKING_ESTADO 0x12B4

// Mecánica, batería, GPS, INA228
#define VP_TEXTO_C1_M3        0x1300
#define VP_TEXTO_C2_M4        0x1320
#define VP_TEXTO_BATERIA      0x1340
#define VP_ICONO_BATERIA      0x1354
#define VP_TEXTO_GPS_POS      0x1360
#define VP_TEXTO_GPS_UTC      0x1384
#define VP_TEXTO_INA_V        0x13A0
#define VP_TEXTO_INA_A        0x13B0
#define VP_TEXTO_INA_W        0x13C0
#define VP_TEXTO_INA_TEMP     0x13D0

// Estación y teclados DWIN (nuevo v1.0.19)
#define VP_TEXTO_INDICATIVO_ESTACION 0x1400
#define VP_TEXTO_PAIS_ESTACION       0x1410
#define VP_REGION_IARU               0x1430
#define VP_TEXTO_LOCATOR_ESTACION    0x1432
#define VP_LOCATOR_AUTO_GPS          0x143C
#define VP_EDITAR_INDICATIVO         0x143E
#define VP_EDITAR_PAIS               0x1440
#define VP_EDITAR_REGION_IARU        0x1442
#define VP_EDITAR_LOCATOR            0x1444
#define VP_GUARDAR_ESTACION          0x1446
#define VP_ESTADO_CONFIG_ESTACION    0x1448
#define VP_TEXTO_TECLADO              0x1468
#define VP_EVENTO_TECLADO_TEXTO       0x14A8
#define VP_CAPA_TECLADO_TEXTO         0x14AA
#define VP_CAMPO_TECLADO_ACTIVO       0x14AC
#define VP_TEXTO_TECLADO_NUMERICO     0x14AE
#define VP_EVENTO_TECLADO_NUMERICO    0x14B6

// IDs de página DGUS: configuración de sistema y teclados personalizados.
#define DWIN_PAGINA_CONFIG_ESTACION   6
#define DWIN_PAGINA_TECLADO_TEXTO     7
#define DWIN_PAGINA_TECLADO_NUMERICO  8

// Códigos especiales enviados como valor de VP_EVENTO_TECLADO_*.
#define DWIN_TECLA_RETROCESO          0x0100
#define DWIN_TECLA_LIMPIAR            0x0101
#define DWIN_TECLA_MAYUSCULAS         0x0102
#define DWIN_TECLA_SIMBOLOS           0x0103
#define DWIN_TECLA_LETRAS             0x0104
#define DWIN_TECLA_CANCELAR           0x0105
#define DWIN_TECLA_ACEPTAR            0x0106

// ----------------------------------------------------------------------------
// Verificación de solapes en tiempo de compilación
// ----------------------------------------------------------------------------
#define VP_SIN_SOLAPE(vp, palabras, siguiente) \
    static_assert((vp) + (palabras) <= (siguiente), \
                  #vp " se solapa con " #siguiente)

VP_SIN_SOLAPE(VP_ICONO_TX,               VPW_U16,                VP_ICONO_LINK);
VP_SIN_SOLAPE(VP_ICONO_LINK,             VPW_U16,                VP_ICONO_PROTOCOLO);
VP_SIN_SOLAPE(VP_ICONO_PROTOCOLO,        VPW_U16,                VP_ICONO_MODO);
VP_SIN_SOLAPE(VP_ICONO_MODO,             VPW_U16,                VP_ICONO_ALARMA);
VP_SIN_SOLAPE(VP_ICONO_ALARMA,           VPW_U16,                VP_ANTENA_ACTIVA);
VP_SIN_SOLAPE(VP_ANTENA_ACTIVA,          VPW_U16,                VP_BANDA_ACTIVA);
VP_SIN_SOLAPE(VP_BANDA_ACTIVA,           VPW_U16,                VP_ERROR_BANDA);
VP_SIN_SOLAPE(VP_ERROR_BANDA,            VPW_U16,                VP_ICONO_DEGRADADO);
VP_SIN_SOLAPE(VP_ICONO_DEGRADADO,        VPW_U16,                VP_TEXTO_ANTENA);
VP_SIN_SOLAPE(VP_TEXTO_ANTENA,           VPW_TXT_ANTENA,         VP_TEXTO_BANDA);
VP_SIN_SOLAPE(VP_TEXTO_BANDA,            VPW_TXT_BANDA,          VP_TEXTO_DEGRADADO);
VP_SIN_SOLAPE(VP_TEXTO_DEGRADADO,        VPW_TXT_DEGRADADO,      VP_TEXTO_ALARMA);
VP_SIN_SOLAPE(VP_TEXTO_ALARMA,           VPW_TXT_ALARMA,         VP_TEXTO_AUTOTUNE);
VP_SIN_SOLAPE(VP_TEXTO_AUTOTUNE,         VPW_TXT_AUTOTUNE,       VP_TEXTO_VIENTO);
VP_SIN_SOLAPE(VP_TEXTO_VIENTO,           VPW_TXT_VIENTO,         VP_ICONO_PARKING);
VP_SIN_SOLAPE(VP_ICONO_PARKING,          VPW_U16,                VP_TEXTO_PARKING);
VP_SIN_SOLAPE(VP_TEXTO_PARKING,          VPW_TXT_PARKING,        VP_LIMITE_PARKING_KMH);
VP_SIN_SOLAPE(VP_LIMITE_PARKING_KMH,     VPW_U16,                VP_LIMITE_DESPARKING_KMH);
VP_SIN_SOLAPE(VP_LIMITE_DESPARKING_KMH,  VPW_U16,                VP_LIMITE_TOLERANCIA_DEG);
VP_SIN_SOLAPE(VP_LIMITE_TOLERANCIA_DEG,  VPW_U16,                VP_BOTON_PARKING);
VP_SIN_SOLAPE(VP_BOTON_PARKING,          VPW_U16,                VP_BOTON_GUARDAR_LIMITES);
VP_SIN_SOLAPE(VP_BOTON_GUARDAR_LIMITES,  VPW_U16,                VP_ICONO_CALEFACTOR);
VP_SIN_SOLAPE(VP_ICONO_CALEFACTOR,       VPW_U16,                VP_TEXTO_VIENTO_CAOTICO);
VP_SIN_SOLAPE(VP_TEXTO_VIENTO_CAOTICO,   VPW_TXT_VIENTO_CAOTICO, VP_BOTON_C1_MAS);
VP_SIN_SOLAPE(VP_BOTON_C1_MAS,           VPW_U16,                VP_BOTON_C1_MENOS);
VP_SIN_SOLAPE(VP_BOTON_C1_MENOS,         VPW_U16,                VP_BOTON_C2_MAS);
VP_SIN_SOLAPE(VP_BOTON_C2_MAS,           VPW_U16,                VP_BOTON_C2_MENOS);
VP_SIN_SOLAPE(VP_BOTON_C2_MENOS,         VPW_U16,                VP_BOTON_HOMING_C1);
VP_SIN_SOLAPE(VP_BOTON_HOMING_C1,        VPW_U16,                VP_BOTON_HOMING_C2);
VP_SIN_SOLAPE(VP_BOTON_HOMING_C2,        VPW_U16,                VP_BOTON_HOMING_M3);
VP_SIN_SOLAPE(VP_BOTON_HOMING_M3,        VPW_U16,                VP_BOTON_HOMING_M4);
VP_SIN_SOLAPE(VP_BOTON_HOMING_M4,        VPW_U16,                VP_AGUJA_AZIMUT);
static_assert(VP_BOTON_HOMING_M4 + VPW_U16 <= VP_AGUJA_AZIMUT,
              "VPs de homing se solapan con la zona de azimut");
VP_SIN_SOLAPE(VP_AGUJA_AZIMUT,           VPW_U16,                VP_TEXTO_AZIMUT);
VP_SIN_SOLAPE(VP_TEXTO_AZIMUT,           VPW_TXT_AZIMUT,         VP_BARRA_ELEVACION);
VP_SIN_SOLAPE(VP_BARRA_ELEVACION,        VPW_U16,                VP_TEXTO_ELEVACION);
VP_SIN_SOLAPE(VP_TEXTO_ELEVACION,        VPW_TXT_ELEVACION,      VP_TEXTO_VIENTO_VEL);
VP_SIN_SOLAPE(VP_TEXTO_VIENTO_VEL,       VPW_TXT_VIENTO_VEL,     VP_TEXTO_VIENTO_DIR);
VP_SIN_SOLAPE(VP_TEXTO_VIENTO_DIR,       VPW_TXT_VIENTO_DIR,     VP_TEXTO_VIENTO_GRADOS);
VP_SIN_SOLAPE(VP_TEXTO_VIENTO_GRADOS,    VPW_TXT_VIENTO_GRADOS,  VP_ICONO_VIENTO);
VP_SIN_SOLAPE(VP_ICONO_VIENTO,           VPW_U16,                VP_ICONO_PERFIL);
VP_SIN_SOLAPE(VP_ICONO_PERFIL,           VPW_U16,                VP_TEXTO_FRECUENCIA);
VP_SIN_SOLAPE(VP_TEXTO_FRECUENCIA,       VPW_TXT_FRECUENCIA,     VP_TEXTO_ROE);
VP_SIN_SOLAPE(VP_TEXTO_ROE,              VPW_TXT_ROE,            VP_COLOR_ROE);
VP_SIN_SOLAPE(VP_COLOR_ROE,              VPW_U16,                VP_TEXTO_POTENCIA);
VP_SIN_SOLAPE(VP_TEXTO_POTENCIA,         VPW_TXT_POTENCIA,       VP_TEXTO_CLIMA);
VP_SIN_SOLAPE(VP_TEXTO_CLIMA,            VPW_TXT_CLIMA,          VP_TEXTO_SATELITES);
VP_SIN_SOLAPE(VP_TEXTO_SATELITES,        VPW_TXT_SATELITES,      VP_TEXTO_GRADOS_C1);
VP_SIN_SOLAPE(VP_TEXTO_GRADOS_C1,        VPW_TXT_GRADOS,         VP_TEXTO_GRADOS_C2);
VP_SIN_SOLAPE(VP_TEXTO_GRADOS_C2,        VPW_TXT_GRADOS,         VP_TEXTO_PULSOS_C1);
VP_SIN_SOLAPE(VP_TEXTO_PULSOS_C1,        VPW_TXT_PULSOS,         VP_TEXTO_PULSOS_C2);
VP_SIN_SOLAPE(VP_TEXTO_PULSOS_C2,        VPW_TXT_PULSOS,         VP_TEXTO_METEO_TEMP);
VP_SIN_SOLAPE(VP_TEXTO_METEO_TEMP,       VPW_TXT_METEO,          VP_TEXTO_METEO_HUM);
VP_SIN_SOLAPE(VP_TEXTO_METEO_HUM,        VPW_TXT_METEO,          VP_TEXTO_METEO_HPA);
VP_SIN_SOLAPE(VP_TEXTO_METEO_HPA,        VPW_TXT_METEO,          VP_TEXTO_ELEC_V);
VP_SIN_SOLAPE(VP_TEXTO_ELEC_V,           VPW_TXT_ELEC,           VP_TEXTO_ELEC_A);
VP_SIN_SOLAPE(VP_TEXTO_ELEC_A,           VPW_TXT_ELEC,           VP_TEXTO_ELEC_W);
VP_SIN_SOLAPE(VP_TEXTO_ELEC_W,           VPW_TXT_ELEC,           VP_TEXTO_ELEC_TEMP);
VP_SIN_SOLAPE(VP_TEXTO_ELEC_TEMP,        VPW_TXT_ELEC,           VP_TEXTO_FECHA);
VP_SIN_SOLAPE(VP_TEXTO_FECHA,            VPW_TXT_FECHA,          VP_TEXTO_HORA_MIN);
VP_SIN_SOLAPE(VP_TEXTO_HORA_MIN,         VPW_TXT_HORA,           VP_TEXTO_SEGUNDOS);
VP_SIN_SOLAPE(VP_TEXTO_SEGUNDOS,         VPW_TXT_SEGUNDOS,       VP_BOTON_PARKING_ESTADO);
VP_SIN_SOLAPE(VP_BOTON_PARKING_ESTADO,   VPW_U16,                VP_TEXTO_C1_M3);
VP_SIN_SOLAPE(VP_TEXTO_C1_M3,            VPW_TXT_C1_M3,          VP_TEXTO_C2_M4);
VP_SIN_SOLAPE(VP_TEXTO_C2_M4,            VPW_TXT_C2_M4,          VP_TEXTO_BATERIA);
VP_SIN_SOLAPE(VP_TEXTO_BATERIA,          VPW_TXT_BATERIA,        VP_ICONO_BATERIA);
VP_SIN_SOLAPE(VP_ICONO_BATERIA,          VPW_U16,                VP_TEXTO_GPS_POS);
VP_SIN_SOLAPE(VP_TEXTO_GPS_POS,          VPW_TXT_GPS_POS,        VP_TEXTO_GPS_UTC);
VP_SIN_SOLAPE(VP_TEXTO_GPS_UTC,          VPW_TXT_GPS_UTC,        VP_TEXTO_INA_V);
VP_SIN_SOLAPE(VP_TEXTO_INA_V,            VPW_TXT_INA,            VP_TEXTO_INA_A);
VP_SIN_SOLAPE(VP_TEXTO_INA_A,            VPW_TXT_INA,            VP_TEXTO_INA_W);
VP_SIN_SOLAPE(VP_TEXTO_INA_W,            VPW_TXT_INA,            VP_TEXTO_INA_TEMP);
static_assert(VP_TEXTO_INA_TEMP + VPW_TXT_INA <= 0x1400,
              "VP_TEXTO_INA_TEMP se sale de la zona 0x13xx");
VP_SIN_SOLAPE(VP_TEXTO_INDICATIVO_ESTACION, VPW_TXT_INDICATIVO,
              VP_TEXTO_PAIS_ESTACION);
VP_SIN_SOLAPE(VP_TEXTO_PAIS_ESTACION, VPW_TXT_PAIS, VP_REGION_IARU);
VP_SIN_SOLAPE(VP_REGION_IARU, VPW_U16, VP_TEXTO_LOCATOR_ESTACION);
VP_SIN_SOLAPE(VP_TEXTO_LOCATOR_ESTACION, VPW_TXT_LOCATOR, VP_LOCATOR_AUTO_GPS);
VP_SIN_SOLAPE(VP_LOCATOR_AUTO_GPS, VPW_U16, VP_EDITAR_INDICATIVO);
VP_SIN_SOLAPE(VP_EDITAR_INDICATIVO, VPW_U16, VP_EDITAR_PAIS);
VP_SIN_SOLAPE(VP_EDITAR_PAIS, VPW_U16, VP_EDITAR_REGION_IARU);
VP_SIN_SOLAPE(VP_EDITAR_REGION_IARU, VPW_U16, VP_EDITAR_LOCATOR);
VP_SIN_SOLAPE(VP_EDITAR_LOCATOR, VPW_U16, VP_GUARDAR_ESTACION);
VP_SIN_SOLAPE(VP_GUARDAR_ESTACION, VPW_U16, VP_ESTADO_CONFIG_ESTACION);
VP_SIN_SOLAPE(VP_ESTADO_CONFIG_ESTACION, VPW_TXT_CONFIG_ESTACION,
              VP_TEXTO_TECLADO);
VP_SIN_SOLAPE(VP_TEXTO_TECLADO, VPW_TXT_TECLADO, VP_EVENTO_TECLADO_TEXTO);
VP_SIN_SOLAPE(VP_EVENTO_TECLADO_TEXTO, VPW_U16, VP_CAPA_TECLADO_TEXTO);
VP_SIN_SOLAPE(VP_CAPA_TECLADO_TEXTO, VPW_U16, VP_CAMPO_TECLADO_ACTIVO);
VP_SIN_SOLAPE(VP_CAMPO_TECLADO_ACTIVO, VPW_U16, VP_TEXTO_TECLADO_NUMERICO);
VP_SIN_SOLAPE(VP_TEXTO_TECLADO_NUMERICO, VPW_TXT_TECLADO_NUM,
              VP_EVENTO_TECLADO_NUMERICO);
static_assert(VP_EVENTO_TECLADO_NUMERICO + VPW_U16 <= 0x14B8,
              "VP_EVENTO_TECLADO_NUMERICO se sale del bloque v1.0.19");

// ============================================================================
// CLASE CONTROLADORA DWIN
// ============================================================================
class PantallaDWIN {
private:
    HardwareSerial* _serialDwin = nullptr;
    bool _habilitada = false;

    void enviarComando(const uint8_t* frame, size_t len) {
        if (!_habilitada || !_serialDwin) return;
        _serialDwin->write(frame, len);
    }

public:
    PantallaDWIN() {}

    // ---------------------------------------------------------------
    // Inicialización
    // ---------------------------------------------------------------
    void begin(HardwareSerial& serialPort, int rxPin, int txPin, long baud = 115200) {
        _serialDwin = &serialPort;
        _serialDwin->begin(baud, SERIAL_8N1, rxPin, txPin);
        _habilitada = true;
    }

    // ---------------------------------------------------------------
    // Escritura de enteros de 16 bits y textos
    // ---------------------------------------------------------------
    void escribirVP16(uint16_t vp, uint16_t valor) {
        uint8_t frame[8] = {
            0x5A, 0xA5, 0x05, 0x82,
            (uint8_t)(vp >> 8), (uint8_t)(vp & 0xFF),
            (uint8_t)(valor >> 8), (uint8_t)(valor & 0xFF)
        };
        enviarComando(frame, sizeof(frame));
    }

    void escribirTextoVP(uint16_t vp, const char* texto, uint8_t maxLen) {
        if (!_habilitada || !_serialDwin) return;
        if (!texto) texto = "";
        uint8_t lenTexto = strlen(texto);
        if (lenTexto > maxLen) lenTexto = maxLen;

        uint8_t byteCount = 3 + maxLen;
        uint8_t header[6] = {
            0x5A, 0xA5, byteCount, 0x82,
            (uint8_t)(vp >> 8), (uint8_t)(vp & 0xFF)
        };
        _serialDwin->write(header, 6);
        _serialDwin->write((const uint8_t*)texto, lenTexto);
        for (uint8_t i = lenTexto; i < maxLen; i++) {
            _serialDwin->write((uint8_t)0x00);
        }
    }

    void cambiarPagina(uint16_t idPagina) {
        uint8_t frame[10] = {
            0x5A, 0xA5, 0x07, 0x82, 0x00, 0x84, 0x5A, 0x01,
            (uint8_t)(idPagina >> 8), (uint8_t)(idPagina & 0xFF)
        };
        enviarComando(frame, sizeof(frame));
    }

    // ---------------------------------------------------------------
    // Lectura de eventos táctiles
    // ---------------------------------------------------------------
    bool leerEventoTactil(uint16_t& vpOut, uint16_t& valOut) {
        if (!_habilitada || !_serialDwin) return false;
        if (_serialDwin->available() < 9) return false;
        if (_serialDwin->read() != 0x5A) return false;
        if (_serialDwin->read() != 0xA5) return false;
        uint8_t len = _serialDwin->read();
        if (len < 6 || _serialDwin->available() < len) return false;
        uint8_t cmd = _serialDwin->read();
        uint8_t consumidos = 1;
        bool ok = false;
        if (cmd == 0x83 && _serialDwin->available() >= 5) {
            uint8_t vpH   = _serialDwin->read();
            uint8_t vpL   = _serialDwin->read();
            uint8_t words = _serialDwin->read();
            uint8_t dH    = _serialDwin->read();
            uint8_t dL    = _serialDwin->read();
            consumidos += 5;
            if (words >= 1) {
                vpOut  = ((uint16_t)vpH << 8) | vpL;
                valOut = ((uint16_t)dH << 8) | dL;
                ok = true;
            }
        }
        while (consumidos < len && _serialDwin->available() > 0) {
            _serialDwin->read();
            consumidos++;
        }
        return ok;
    }

    // ---------------------------------------------------------------
    // Nombre del componente degradado
    // ---------------------------------------------------------------
    const char* componenteDegradado(uint64_t flags) const {
        if (flags & FLAG_MOTOR_C1_DEG)         return "Motor C1";
        if (flags & FLAG_MOTOR_C2_DEG)         return "Motor C2";
        if (flags & FLAG_MOTOR_M3_DEG)         return "Motor M3";
        if (flags & FLAG_MOTOR_M4_DEG)         return "Motor M4";
        if (flags & FLAG_ENCODER_MOTOR_C1_DEG) return "Enc Motor C1";
        if (flags & FLAG_ENCODER_EJE_C1_DEG)   return "Enc Eje C1";
        if (flags & FLAG_ENCODER_MOTOR_C2_DEG) return "Enc Motor C2";
        if (flags & FLAG_ENCODER_EJE_C2_DEG)   return "Enc Eje C2";
        if (flags & FLAG_ENCODER_MOTOR_M3_DEG) return "Enc Motor M3";
        if (flags & FLAG_ENCODER_EJE_M3_DEG)   return "Enc Eje M3";
        if (flags & FLAG_ENCODER_MOTOR_M4_DEG) return "Enc Motor M4";
        if (flags & FLAG_ENCODER_EJE_M4_DEG)   return "Enc Eje M4";
        if (flags & FLAG_FC_C1_DEG)            return "FC C1";
        if (flags & FLAG_FC_C2_DEG)            return "FC C2";
        if (flags & FLAG_FC_M3_DEG)            return "FC M3";
        if (flags & FLAG_FC_M4_DEG)            return "FC M4";
        if (flags & FLAG_TCA9555_DEG)          return "TCA9555";
        if (flags & FLAG_BNO_AZ_ERROR)         return "BNO085 Az";
        if (flags & FLAG_BNO_EL_ERROR)         return "BNO085 El";
        if (flags & FLAG_INA228_ERROR)         return "INA228";
        if (flags & FLAG_ADS_RF_ERROR)         return "ADS1115 RF";
        if (flags & FLAG_CLIMA_ERROR)          return "Clima";
        if (flags & FLAG_GPS_DEG)              return "GPS";
        if (flags & FLAG_WIND_SENSOR_ERROR)    return "Sensor Viento";
        return "OK";
    }

    // ---------------------------------------------------------------
    // Conversión de cuentas de encoder a grados
    // ---------------------------------------------------------------
    float cuentasAGrados(int64_t posCuentas, uint32_t cuentasPorVuelta,
                         float rangoGrados) const {
        if (cuentasPorVuelta == 0) return 0.0f;
        return ((float)posCuentas / (float)cuentasPorVuelta) * rangoGrados;
    }

    // ---------------------------------------------------------------
    // Helpers de viento y parking (nuevo v1.0.18)
    // ---------------------------------------------------------------
    // Devuelve el valor del icono de viento (0..4) a partir de la velocidad
    // y del flag caótico. 0=Sin viento, 1=Brisa, 2=Fuerte, 3=Huracán,
    // 4=Caótico.
    static uint8_t iconoVientoDesdeVelocidad(float kmh, bool caotico) {
        if (caotico)         return 4;
        if (kmh >= 70.0f)    return 3;
        if (kmh >= 30.0f)    return 2;
        if (kmh >= 10.0f)    return 1;
        return 0;
    }

    // Devuelve el valor del estado visual del botón APARCAR (0..4).
    // 0=IDLE, 1=viento, 2=enlace, 3=forzado, 4=caótico.
    static uint8_t estadoBotonParking(uint8_t parkingState, uint8_t parkingMotivo,
                                       bool caotico) {
        if (parkingState == 1 && caotico)  return 4;  // ACTIVO + caótico
        if (parkingState == 2)             return 3;  // FORZADO
        if (parkingState == 1) {
            if (parkingMotivo == 1)        return 1;  // VIENTO
            if (parkingMotivo == 2)        return 2;  // ENLACE
        }
        return 0;  // IDLE
    }

    // ---------------------------------------------------------------
    // Escritura de los límites de viento (solo para Page 4)
    // ---------------------------------------------------------------
    void escribirLimites(uint16_t parkingKmh, uint16_t desparkingKmh,
                         uint16_t toleranciaDeg) {
        escribirVP16(VP_LIMITE_PARKING_KMH,    parkingKmh);
        escribirVP16(VP_LIMITE_DESPARKING_KMH, desparkingKmh);
        escribirVP16(VP_LIMITE_TOLERANCIA_DEG, toleranciaDeg);
    }

    // ---------------------------------------------------------------
    // Actualización completa de la interfaz
    // ---------------------------------------------------------------
    void actualizarInterfaz(const PayloadTramaA& tramaA, const PayloadTramaB& tramaB,
                            uint64_t freqHz, bool linkOk, bool ptxTx,
                            uint8_t modoAntena, uint8_t protoActivo,
                            float azObjetivo, float elObjetivo,
                            const char* autotuneWarn = nullptr) {
        char buf[48];

        // ---------------------------------------------------------------
        // 1. Barra superior: iconos de estado
        // ---------------------------------------------------------------
        escribirVP16(VP_ICONO_TX, ptxTx ? 1 : 0);
        escribirVP16(VP_ICONO_LINK, linkOk ? 2 : 0);
        escribirVP16(VP_ICONO_PROTOCOLO, protoActivo);
        escribirVP16(VP_ICONO_MODO, modoAntena);
        escribirVP16(VP_ICONO_PERFIL, tramaA.perfilActivo & 0x07);

        // ---------------------------------------------------------------
        // 2. Alarma prioritaria
        // ---------------------------------------------------------------
        uint16_t alarma = 0;
        if (tramaA.flags_sistema & FLAG_MODO_DEGRADADO)           alarma = 1;
        else if (tramaA.flags_sistema & FLAG_BANDA_NO_COMPATIBLE) alarma = 2;
        else if (tramaA.flags_sistema & FLAG_SOBRECORRIENTE)      alarma = 3;
        else if (tramaA.flags_sistema & FLAG_TEMP_ALTA)           alarma = 4;
        else if (tramaA.roe > UMBRAL_ROE_AMARILLO)                alarma = 5;
        else if (tramaA.flags_sistema & FLAG_WATCHDOG)            alarma = 6;
        escribirVP16(VP_ICONO_ALARMA, alarma);

        const char* txtAlarma = "OK";
        switch (alarma) {
            case 1: txtAlarma = "MODO DEGRADADO";              break;
            case 2: txtAlarma = "BANDA NO COMPATIBLE";         break;
            case 3: txtAlarma = "SOBRECARGA: REVISAR MOTORES"; break;
            case 4: txtAlarma = "TEMPERATURA ALTA";            break;
            case 5: txtAlarma = "ROE ALTA";                    break;
            case 6: txtAlarma = "SIN ENLACE (WATCHDOG)";       break;
            default: break;
        }
        escribirTextoVP(VP_TEXTO_ALARMA, txtAlarma, VPW_TXT_ALARMA * 2);

        // ---------------------------------------------------------------
        // 3. Aviso de autotune
        // ---------------------------------------------------------------
        escribirTextoVP(VP_TEXTO_AUTOTUNE, autotuneWarn ? autotuneWarn : "",
                        VPW_TXT_AUTOTUNE * 2);

        // ---------------------------------------------------------------
        // 4. Modo degradado
        // ---------------------------------------------------------------
        bool degradado = (tramaA.flags_sistema & FLAG_MODO_DEGRADADO) != 0;
        escribirVP16(VP_ICONO_DEGRADADO, degradado ? 1 : 0);
        if (degradado) {
            snprintf(buf, sizeof(buf), "DEG: %s", componenteDegradado(tramaA.flags_sistema));
        } else if (alarma != 0) {
            snprintf(buf, sizeof(buf), "%s", txtAlarma);
        } else {
            snprintf(buf, sizeof(buf), "OK");
        }
        escribirTextoVP(VP_TEXTO_DEGRADADO, buf, VPW_TXT_DEGRADADO * 2);

        // ---------------------------------------------------------------
        // 5. Antena y banda activas
        // ---------------------------------------------------------------
        escribirVP16(VP_ANTENA_ACTIVA, tramaA.antenaActiva);
        escribirVP16(VP_BANDA_ACTIVA, tramaA.bandaActiva);
        snprintf(buf, sizeof(buf), "%s", nombreAntena(tramaA.antenaActiva));
        escribirTextoVP(VP_TEXTO_ANTENA, buf, VPW_TXT_ANTENA * 2);
        if (tramaA.bandaActiva < NUM_BANDAS_TOTALES) {
            snprintf(buf, sizeof(buf), "%s", BANDAS_TODAS[tramaA.bandaActiva].nombre);
        } else {
            snprintf(buf, sizeof(buf), "--");
        }
        escribirTextoVP(VP_TEXTO_BANDA, buf, VPW_TXT_BANDA * 2);
        escribirVP16(VP_ERROR_BANDA,
                     (tramaA.flags_sistema & FLAG_BANDA_NO_COMPATIBLE) ? 1 : 0);

        // ---------------------------------------------------------------
        // 6. Brújula y elevación
        // ---------------------------------------------------------------
        uint16_t azDec = (uint16_t)(constrainFloat(tramaA.angulo_brujula, 0.0f, 360.0f) * 10.0f);
        escribirVP16(VP_AGUJA_AZIMUT, azDec);
        int grados = (int)tramaA.angulo_brujula;
        int minutos = (int)((tramaA.angulo_brujula - grados) * 60.0f);
        if (minutos < 0) minutos = 0;
        snprintf(buf, sizeof(buf), "%03d\xB0 %02d'", grados, minutos);
        escribirTextoVP(VP_TEXTO_AZIMUT, buf, VPW_TXT_AZIMUT * 2);

        uint16_t elDec = (uint16_t)(constrainFloat(tramaA.angulo_elevacion, 0.0f, 180.0f) * 10.0f);
        escribirVP16(VP_BARRA_ELEVACION, elDec);
        snprintf(buf, sizeof(buf), "EL: %.1f\xB0", tramaA.angulo_elevacion);
        escribirTextoVP(VP_TEXTO_ELEVACION, buf, VPW_TXT_ELEVACION * 2);

        // ---------------------------------------------------------------
        // 7. Radar de satélites
        // ---------------------------------------------------------------
        snprintf(buf, sizeof(buf), "SAT: %u/%u", tramaB.sat_usados, tramaB.sat_total);
        escribirTextoVP(VP_TEXTO_SATELITES, buf, VPW_TXT_SATELITES * 2);

        // ---------------------------------------------------------------
        // 8. Panel derecho: frecuencia, ROE, potencia
        // ---------------------------------------------------------------
        snprintf(buf, sizeof(buf), "%.3f MHz", freqHz / 1000000.0);
        escribirTextoVP(VP_TEXTO_FRECUENCIA, buf, VPW_TXT_FRECUENCIA * 2);

        snprintf(buf, sizeof(buf), "%.1f : 1", tramaA.roe);
        escribirTextoVP(VP_TEXTO_ROE, buf, VPW_TXT_ROE * 2);
        escribirVP16(VP_COLOR_ROE,
                     (tramaA.roe < UMBRAL_ROE_VERDE) ? 0 :
                     ((tramaA.roe <= UMBRAL_ROE_AMARILLO) ? 1 : 2));

        snprintf(buf, sizeof(buf), "%.1f W", tramaA.potencia);
        escribirTextoVP(VP_TEXTO_POTENCIA, buf, VPW_TXT_POTENCIA * 2);

        // ---------------------------------------------------------------
        // 9. Sintonía y acople (grados de C1/C2, nuevo v1.0.18)
        // ---------------------------------------------------------------
        float gradosC1 = cuentasAGrados(tramaA.pos_C1_eje, tramaA.cuentasPorVueltaC1, 90.0f);
        float gradosC2 = cuentasAGrados(tramaA.pos_C2_eje, tramaA.cuentasPorVueltaC2, 90.0f);
        snprintf(buf, sizeof(buf), "%.2f\xB0", gradosC1);
        escribirTextoVP(VP_TEXTO_GRADOS_C1, buf, VPW_TXT_GRADOS * 2);
        snprintf(buf, sizeof(buf), "%.2f\xB0", gradosC2);
        escribirTextoVP(VP_TEXTO_GRADOS_C2, buf, VPW_TXT_GRADOS * 2);

        // ---------------------------------------------------------------
        // 10. Meteorología (3 campos separados, nuevo v1.0.18)
        // ---------------------------------------------------------------
        snprintf(buf, sizeof(buf), "%.1f C", tramaA.temp);
        escribirTextoVP(VP_TEXTO_METEO_TEMP, buf, VPW_TXT_METEO * 2);
        snprintf(buf, sizeof(buf), "%.0f %%", tramaA.humedad);
        escribirTextoVP(VP_TEXTO_METEO_HUM, buf, VPW_TXT_METEO * 2);
        snprintf(buf, sizeof(buf), "%.0f hPa", tramaA.presion);
        escribirTextoVP(VP_TEXTO_METEO_HPA, buf, VPW_TXT_METEO * 2);

        // ---------------------------------------------------------------
        // 11. Estado visual del botón APARCAR (nuevo v1.0.18)
        // ---------------------------------------------------------------
        bool windCaotico = (tramaA.flags_sistema & FLAG_WIND_CAOTICO) != 0;
        uint8_t estadoBoton = estadoBotonParking(tramaA.parking_state,
                                                  tramaA.parking_motivo,
                                                  windCaotico);
        escribirVP16(VP_BOTON_PARKING_ESTADO, estadoBoton);

        // ---------------------------------------------------------------
        // 12. Botones C1+/C1-/C2+/C2- (los estados visuales los gestiona
        // la DWIN con imágenes estáticas; no necesitan escritura por firmware)
        // ---------------------------------------------------------------

        // ---------------------------------------------------------------
        // 13. Fecha, hora y segundos (3 VPs separados, nuevo v1.0.18)
        // ---------------------------------------------------------------
        if (tramaB.dia > 0 && tramaB.mes > 0 && tramaB.anio > 0) {
            snprintf(buf, sizeof(buf), "%02u/%02u/%02u",
                     tramaB.dia, tramaB.mes, (unsigned)(tramaB.anio % 100));
            escribirTextoVP(VP_TEXTO_FECHA, buf, VPW_TXT_FECHA * 2);
        } else {
            escribirTextoVP(VP_TEXTO_FECHA, "--/--/--", VPW_TXT_FECHA * 2);
        }
        uint32_t segDia = tramaB.hora_utc % 86400UL;
        uint16_t hh = (uint16_t)(segDia / 3600UL);
        uint16_t mm = (uint16_t)((segDia % 3600UL) / 60UL);
        uint16_t ss = (uint16_t)(segDia % 60UL);
        snprintf(buf, sizeof(buf), "%02u:%02u", hh, mm);
        escribirTextoVP(VP_TEXTO_HORA_MIN, buf, VPW_TXT_HORA * 2);
        snprintf(buf, sizeof(buf), "%02u", ss);
        escribirTextoVP(VP_TEXTO_SEGUNDOS, buf, VPW_TXT_SEGUNDOS * 2);

        // ---------------------------------------------------------------
        // 14. Panel inferior: condensadores (pulsos, nuevo v1.0.18)
        // ---------------------------------------------------------------
        snprintf(buf, sizeof(buf), "%lld", (long long)tramaA.pos_C1_eje);
        escribirTextoVP(VP_TEXTO_PULSOS_C1, buf, VPW_TXT_PULSOS * 2);
        snprintf(buf, sizeof(buf), "%lld", (long long)tramaA.pos_C2_eje);
        escribirTextoVP(VP_TEXTO_PULSOS_C2, buf, VPW_TXT_PULSOS * 2);

        // ---------------------------------------------------------------
        // 15. Telemetría eléctrica (4 campos separados, nuevo v1.0.18)
        // ---------------------------------------------------------------
        snprintf(buf, sizeof(buf), "%.1f V", tramaA.ina_voltaje_bus);
        escribirTextoVP(VP_TEXTO_ELEC_V, buf, VPW_TXT_ELEC * 2);
        snprintf(buf, sizeof(buf), "%.2f A", tramaA.ina_corriente);
        escribirTextoVP(VP_TEXTO_ELEC_A, buf, VPW_TXT_ELEC * 2);
        snprintf(buf, sizeof(buf), "%.2f W", tramaA.ina_potencia);
        escribirTextoVP(VP_TEXTO_ELEC_W, buf, VPW_TXT_ELEC * 2);
        snprintf(buf, sizeof(buf), "%.1f \xB0""C", tramaA.ina_temp);
        escribirTextoVP(VP_TEXTO_ELEC_TEMP, buf, VPW_TXT_ELEC * 2);

        // ---------------------------------------------------------------
        // 16. Viento (3 campos separados + icono, nuevo v1.0.18)
        // ---------------------------------------------------------------
        float vientoKmh = tramaA.wind_speed_kmh_x10 / 10.0f;
        float vientoDir = tramaA.wind_dir_deg_x10   / 10.0f;
        static const char* RUMBOS[16] = {
            "N", "NNE", "NE", "ENE", "E", "ESE", "SE", "SSE",
            "S", "SSW", "SW", "WSW", "W", "WNW", "NW", "NNW"
        };
        uint8_t brg = tramaA.wind_bearing & 0x0F;
        if (tramaA.wind_valid) {
            snprintf(buf, sizeof(buf), "%.1f km/h", vientoKmh);
            escribirTextoVP(VP_TEXTO_VIENTO_VEL, buf, VPW_TXT_VIENTO_VEL * 2);
            snprintf(buf, sizeof(buf), "%s", RUMBOS[brg]);
            escribirTextoVP(VP_TEXTO_VIENTO_DIR, buf, VPW_TXT_VIENTO_DIR * 2);
            snprintf(buf, sizeof(buf), "%.1f\xB0", vientoDir);
            escribirTextoVP(VP_TEXTO_VIENTO_GRADOS, buf, VPW_TXT_VIENTO_GRADOS * 2);
        } else {
            escribirTextoVP(VP_TEXTO_VIENTO_VEL,    "---", VPW_TXT_VIENTO_VEL * 2);
            escribirTextoVP(VP_TEXTO_VIENTO_DIR,    "---", VPW_TXT_VIENTO_DIR * 2);
            escribirTextoVP(VP_TEXTO_VIENTO_GRADOS, "---", VPW_TXT_VIENTO_GRADOS * 2);
        }
        uint8_t iconoViento = iconoVientoDesdeVelocidad(vientoKmh, windCaotico);
        escribirVP16(VP_ICONO_VIENTO, iconoViento);

        // Aviso de caótico
        escribirTextoVP(VP_TEXTO_VIENTO_CAOTICO,
                        windCaotico ? "CAOTICO" : "",
                        VPW_TXT_VIENTO_CAOTICO * 2);

        // ---------------------------------------------------------------
        // 17. Texto de parking y calefactor
        // ---------------------------------------------------------------
        const char* txtParking = "";
        if (tramaA.parking_state == 2) {
            txtParking = "PARKING: forzado";
        } else if (tramaA.parking_state == 1) {
            if (tramaA.parking_motivo == 1)      txtParking = "PARKING: viento";
            else if (tramaA.parking_motivo == 2) txtParking = "PARKING: sin enlace";
        }
        escribirTextoVP(VP_TEXTO_PARKING, txtParking, VPW_TXT_PARKING * 2);
        escribirVP16(VP_ICONO_CALEFACTOR, tramaA.heat_on ? 1 : 0);

        // ---------------------------------------------------------------
        // 18. Batería
        // ---------------------------------------------------------------
        int pct = constrain(
            (int)((tramaA.ina_voltaje_bus - UMBRAL_BAT_MIN_V) * 100.0f /
                  (UMBRAL_BAT_MAX_V - UMBRAL_BAT_MIN_V)),
            0, 100);
        snprintf(buf, sizeof(buf), "%d%% (%.1fV)", pct, tramaA.ina_voltaje_bus);
        escribirTextoVP(VP_TEXTO_BATERIA, buf, VPW_TXT_BATERIA * 2);
        escribirVP16(VP_ICONO_BATERIA, pct / 25);

        // ---------------------------------------------------------------
        // 19. INA228 (diagnóstico, Page 4)
        // ---------------------------------------------------------------
        if (tramaA.ina_valido) {
            snprintf(buf, sizeof(buf), "%.2f V", tramaA.ina_voltaje_bus);
            escribirTextoVP(VP_TEXTO_INA_V, buf, VPW_TXT_INA * 2);
            snprintf(buf, sizeof(buf), "%.3f A", tramaA.ina_corriente);
            escribirTextoVP(VP_TEXTO_INA_A, buf, VPW_TXT_INA * 2);
            snprintf(buf, sizeof(buf), "%.2f W", tramaA.ina_potencia);
            escribirTextoVP(VP_TEXTO_INA_W, buf, VPW_TXT_INA * 2);
            snprintf(buf, sizeof(buf), "%.1f \xB0""C", tramaA.ina_temp);
            escribirTextoVP(VP_TEXTO_INA_TEMP, buf, VPW_TXT_INA * 2);
        } else {
            escribirTextoVP(VP_TEXTO_INA_V, "--", VPW_TXT_INA * 2);
            escribirTextoVP(VP_TEXTO_INA_A, "--", VPW_TXT_INA * 2);
            escribirTextoVP(VP_TEXTO_INA_W, "--", VPW_TXT_INA * 2);
            escribirTextoVP(VP_TEXTO_INA_TEMP, "--", VPW_TXT_INA * 2);
        }

        // ---------------------------------------------------------------
        // 20. GPS (Page 4)
        // ---------------------------------------------------------------
        if (tramaB.gps_fix_valido) {
            snprintf(buf, sizeof(buf), "%.4f, %.4f (%.0fm)",
                     tramaB.latitud, tramaB.longitud, tramaB.altitud);
            escribirTextoVP(VP_TEXTO_GPS_POS, buf, VPW_TXT_GPS_POS * 2);
            snprintf(buf, sizeof(buf), "%02u:%02u:%02u UTC", hh, mm, ss);
            escribirTextoVP(VP_TEXTO_GPS_UTC, buf, VPW_TXT_GPS_UTC * 2);
        } else {
            escribirTextoVP(VP_TEXTO_GPS_POS, "GPS: Buscando satelites...",
                            VPW_TXT_GPS_POS * 2);
            escribirTextoVP(VP_TEXTO_GPS_UTC, "--:--:-- UTC", VPW_TXT_GPS_UTC * 2);
        }
    }
};

#endif // PANTALLA_DWIN_H
