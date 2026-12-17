// ============================================================================
// CONTROLLER 9300 ARO/SAT - NODO ESCLAVO V.1.0.20
// ESP32-S3 N16R8 + FreeRTOS + AES-256-GCM + 4 Motores NW-GM5840-42
// + 8 Encoders (4 PCNT + 4 ISR) + 2 MCP23017 + 2 BNO085
// + INA228 + ADS1115 RF + TCA9555 (8 relés RF) + GPS QUESCAN G10A-F30
// + Clima AHT20/BMP280 + Spline Cúbico 10 Bandas HF
// + Sensor de viento XS-WSDS01 (RS-485 Modbus RTU vía 2º SC16IS752)
// + Parking automático por viento y por pérdida de enlace
// Autor: EA2EBK
// Fecha: Diciembre 2026
// ============================================================================
// CAMBIOS v1.0.20
// --------------
//  · CMD_HOMING acepta un eje en paramByte (1=C1, 2=C2, 3=M3, 4=M4);
//    ahora mueve y referencia solo ese motor.
//  · No se reinicia la posición si no se detecta el final de carrera.
// ============================================================================
// CAMBIOS v1.0.19
// --------------
//  · Sin cambios funcionales en el Esclavo ni en el enlace: las coordenadas
//    GPS de PayloadTramaB se usan en el Maestro para calcular el locator.
//  · La configuración de estación y su persistencia pertenecen al Maestro.
// ============================================================================
// CAMBIOS v1.0.18
// --------------
//  · VERSION_FIRMWARE = 1.0.18.
//  · PayloadTramaA: se rellena el campo perfilActivo (0-4) en
//    enviarTramaA(). El tamaño sigue siendo 119 B.
//  · PayloadTramaB: el struct ha pasado de 20 B a 24 B con dia/mes/anio.
//    El firmware del Esclavo NO cambia en esta parte: la función
//    gps.obtenerTramaB() ya rellena los 3 campos (ver GPS.h v1.0.18).
//  · Sin cambios funcionales en la lógica de motores, parking, viento,
//    calibración, NVS ni tareas FreeRTOS.
// ============================================================================
// CAMBIOS v1.0.17 (heredados)
// ---------------------------
//  · Estructura modular: los subsistemas se han movido a headers propios:
//      Payload.h        - structs de comunicación
//      SC16IS752.h      - driver I2C -> UART compartido con el Maestro
//      Brujulas.h       - 2× BNO085 con fallback a encoders
//      Encoders.h       - 8 encoders (4 PCNT + 4 ISR)
//      FinCarrera.h     - 12 finales de carrera vía MCP23017
//      GPS.h            - GPS con TinyGPSPlus
//      Watchdog.h       - Task WDT + watchdog de enlace
//      Parking.h        - máquina de estados del parking
//      WindSensor.h     - Modbus RTU del XS-WSDS01
//  · flags_sistema pasa a uint64_t (64 bits).
//  · 6 comandos nuevos: CMD_SET_WIND_LIMIT, CMD_FORZAR_PARKING,
//    CMD_DESPARKING, CMD_GET_WIND_STATUS, CMD_SET_HEAT,
//    CMD_SET_WIND_TOLERANCIA.
//  · Nueva trama TRAMA_WIND_STATUS (0xC9).
//  · Nuevas tareas FreeRTOS: tareaViento (10 Hz) y tareaParking (2 Hz).
//  · Parking: viento > 60 km/h sostenido 1 min → parking.
//            viento < 30 km/h sostenido 2 min → desparking.
//            dentro del parking: viento caótico → 0,0; estable → seguir.
//            elevación siempre 0° durante el parking.
//            pérdida de enlace > 60 s → parking por enlace.
//  · Maestro y Esclavo DEBEN flashearse juntos (PayloadTramaA 119 B).
// ============================================================================

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <Wire.h>
#include <LittleFS.h>
#include <Preferences.h>
#include <Adafruit_ADS1X15.h>
#include <Adafruit_AHTX0.h>
#include <Adafruit_BMP280.h>
#include <INA228.h>
#include <esp_wifi.h>
#include <esp_random.h>
#include <esp_task_wdt.h>
#include "mbedtls/gcm.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

// --- Includes modulares v1.0.17+ ---
#include "Protocolo9300.h"
#include "Payload.h"
#include "SC16IS752.h"
#include "Brujulas.h"
#include "Encoders.h"
#include "FinCarrera.h"
#include "GPS.h"
#include "Watchdog.h"
#include "Parking.h"
#include "WindSensor.h"

// ============================================================================
// PINES (ESCLAVO ESP32-S3 N16R8)
// ============================================================================
// I2C 1 (sensores): ADS1115, INA228, AHT20, BMP280, BNO085 Az, BNO085 El
#define PIN_I2C1_SDA       8
#define PIN_I2C1_SCL       9

// I2C 2 (expansores): MCP23017 #1, MCP23017 #2, TCA9555, SC16IS752 (viento)
#define PIN_I2C2_SDA       15
#define PIN_I2C2_SCL       16

// Step común para los 4 drivers TB6600 (controlados por ENA/DIR del MCP)
#define PIN_MOTOR_STEP     4

// Reset de fábrica (pulsador a GND)
#define PIN_MCP_INT        6
#define PIN_RESET_FISICO   7

// GPS (UART1)
#define PIN_GPS_RX         17
#define PIN_GPS_TX         18

// Los pines de los 8 encoders están en Encoders.h (con #ifndef).

// ============================================================================
// CONSTANTES LOCALES
// ============================================================================
#define TIMEOUT_RESET_FABRICA_MS      5000
#define PERIODO_TAREA_MOTORES_MS      10
#define PERIODO_TAREA_SENSORES_MS     100
#define PERIODO_TAREA_GPS_MS          200
#define PERIODO_TAREA_UDP_MS          5
#define PERIODO_TAREA_FC_MS           20
#define PERIODO_TAREA_VIENTO_MS       100
#define PERIODO_TAREA_PARKING_MS      500
#define PERIODO_ENVIO_TELEMETRIA_MS   250

#define MCP1_ADDR        0x20
#define MCP2_ADDR        0x21
#define MCP_IODIRA       0x00
#define MCP_IODIRB       0x01
#define MCP_GPINTENB     0x05
#define MCP_INTCONB      0x09
#define MCP_IOCON        0x0A
#define MCP_GPPUB        0x0D
#define MCP_GPIOA        0x12
#define MCP_GPIOB        0x13

#define TCA9555_INPUT0   0x00
#define TCA9555_OUTPUT0  0x02
#define TCA9555_CONFIG0  0x06
#define TCA9555_CONFIG1  0x07

#define STEP_PULSO_US_DEFECTO  1000
#define STEP_PULSO_US_MIN      400
#define STEP_PULSO_US_MAX      3000
#define WDT_TIMEOUT_S          10

// --- Autotune dorado (heredado de v1.0.16) ---
#define AT_COARSE_PASO_C1            500
#define AT_COARSE_PUNTOS_C1          11
#define AT_DORADA_ITER_MAX           15
#define AT_DORADA_TOL_CUENTAS        5
#define AT_PHI                       1.6180339887f
#define AT_MEDIDAS_POR_PUNTO         5
#define AT_ESPERA_ESTABILIZACION_MS  150
#define AT_ESPERA_ENTRE_MEDIDAS_MS   20
#define AT_ROE_EXITO                 1.05f
#define AT_ROE_PARADA_REL            0.005f
#define AT_ALTERNANCIAS_MAX          3
#define AT_POTENCIA_MIN_W            0.1f
#define AT_POTENCIA_LECTURAS         5

// ============================================================================
// SEMÁFOROS Y COLAS
// ============================================================================
SemaphoreHandle_t mutexI2C1     = nullptr;
SemaphoreHandle_t mutexI2C2     = nullptr;
SemaphoreHandle_t mutexEstado   = nullptr;
SemaphoreHandle_t mutexCal      = nullptr;
QueueHandle_t     colaComandos  = nullptr;

// ============================================================================
// BUSES I2C
// ============================================================================
TwoWire I2C_Sensores    = TwoWire(0);
TwoWire I2C_Expansores  = TwoWire(1);

// ============================================================================
// SENSORES RAW (ADS1115, INA228, AHT20, BMP280)
// ============================================================================
Adafruit_ADS1115 adsRF;
INA228           ina228(I2C_ADDR_INA228, &I2C_Sensores);
Adafruit_AHTX0   aht20;
Adafruit_BMP280  bmp280(&I2C_Sensores);

// ============================================================================
// MANAGERS MODULARES
// ============================================================================
EncoderManager     encoders;
CompassManager     brujulas;
LimitSwitchManager finalesCarrera;
GPSManager         gps;
WatchdogManager    wdt;
ParkingManager     parking;
WindSensorManager  viento;
SC16IS752*         sc16Viento = nullptr;

// ============================================================================
// RED Y SEGURIDAD
// ============================================================================
WiFiUDP       udp;
Preferences   prefs;

IPAddress     ipMaestro(0, 0, 0, 0);
uint16_t      puertoMaestro = 0;
int           puertoActivo  = PUERTO_UDP_DEFECTO;
bool          modoConfiguracionAP = false;

unsigned char claveAES[32]        = {0};
uint32_t      hashClaveCRC32      = 0;
uint32_t      ultimoNonceAceptado = 0;

// ============================================================================
// ESTADO GLOBAL DEL SISTEMA
// ============================================================================
Antena  antenas[MAX_ANTENAS];
uint8_t antenaActiva     = 0;
uint8_t bandaActiva      = 7;
uint8_t modoAntenaActivo = MODO_ARO_HF;
uint8_t releMapAntena[MAX_ANTENAS];
uint8_t releEstadoActual = 0;

MotorConfig motorCfg[4];
bool        motorHabilitado[4] = {true, true, true, true};

uint64_t flagsSistema = 0;
volatile uint8_t estadoMotorActual = MOTOR_IDLE;
volatile bool abortarMovimiento = false;

uint64_t frecuenciaActual = CAT_FREQ_DEFECTO_HZ;

float roeFiltrada       = 1.0f;
float potenciaDirectaW  = 0.0f;
float inaVoltajeBus     = 0.0f;
float inaCorriente      = 0.0f;
float inaPotencia       = 0.0f;
float inaTemp           = 0.0f;
bool  inaValido         = false;
float tempAmb           = 0.0f;
float humAmb            = 0.0f;
float presAmb           = 1013.25f;

bool adsRfOk    = false;
bool inaOk      = false;
bool climaOk    = false;
bool tca9555Ok  = false;

float factorVoltajeK  = FACTOR_VOLTAJE_K_DEFECTO;
uint8_t perfilCalActivo = 0;

// ============================================================================
// UMBRALES DE VIENTO (persistidos en NVS, sobreescribibles desde Maestro)
// ============================================================================
float windLimiteParkingKmh    = WIND_DEFAULT_PARKING_KMH;
float windLimiteDesparkingKmh = WIND_DEFAULT_DESPARKING_KMH;
float windToleranciaDeg       = WIND_DEFAULT_TOLERANCIA_DEG;

// ============================================================================
// TABLA DE CALIBRACIÓN SPLINE CÚBICO (10 bandas HF × 20 puntos)
// ============================================================================
struct PuntoCal {
    uint64_t frecuenciaHz;
    int64_t  pulsoC1;
    int64_t  pulsoC2;
};
PuntoCal matrizCal[NUM_BANDAS_HF][PUNTOS_POR_BANDA];

// ============================================================================
// PROTOTIPOS
// ============================================================================

// --- MCP23017 / TCA9555 ---
void     mcpWriteReg(uint8_t addr, uint8_t reg, uint8_t val);
uint8_t  mcpReadReg(uint8_t addr, uint8_t reg);
void     inicializarMCP23017();
void     deshabilitarTodosMotores();
void     seleccionarMotorYDireccion(uint8_t motorId, bool dirPositiva);
void     aplicarMascaraMotores(uint8_t motores);
void     tca9555WriteReg(uint8_t reg, uint8_t val);
uint8_t  tca9555ReadReg(uint8_t reg);
bool     inicializarTCA9555();
void     tca9555EscribirRele(uint8_t mascara);
uint8_t  tca9555LeerRele();

// --- Motores ---
void     generarPasoMotor(uint8_t motorId, int64_t pulsos, uint16_t usPulso);
void     moverMotorHacia(uint8_t motorId, int64_t target);
void     detenerMotores();
uint16_t periodoDesdeVelocidad(uint16_t pasosPorSegundo, uint16_t porDefecto);
int64_t  pulsosPorVueltaSalida(uint8_t idx);

// --- Sensores raw ---
void     inicializarSensoresI2C();
void     leerSensoresI2C();
void     leerINA228();
void     leerADS1115RF();
void     leerClima();

// --- Calibración / spline ---
void     inicializarTablaPorDefecto();
void     guardarPerfilLittleFS(uint8_t idPerfil);
void     cargarPerfilLittleFS(uint8_t idPerfil);
int64_t  interpolarSplineCubico(int b, uint64_t freqHz, bool esC1);
void     actualizarPuntoEnTabla(uint64_t freqHz, int64_t c1, int64_t c2);
int      identificarBanda(uint64_t freqHz);

// --- Acciones ---
void     ejecutarCalibracionBrujula();
void     ejecutarAutotune();
void     ejecutarHoming(uint8_t motorId);
void     ejecutarGuardar();

// --- Criptografía y transporte ---
uint32_t calcularCRC32(const uint8_t* datos, size_t len);
bool     descifrarPaqueteGCM(const uint8_t* in, size_t len, uint8_t* out);
void     cifrarYEnviarTrama(const uint8_t* payload, size_t len);
void     enviarTramaA();
void     enviarTramaB();
void     enviarTramaCalibracion(uint8_t banda, uint8_t punto);
void     enviarTramaReleMap();
void     enviarTramaConfigAck(uint8_t comando, uint8_t estado, uint16_t detalle);
void     enviarTramaWindStatus();
void     enviarConfigMotores();
void     enviarConfigEncoders();

// --- Comandos ---
void     procesarComando(const PayloadComando& cmd);

// --- NVS ---
void     hexStringToBytes(const String& hex, uint8_t* out, size_t len);
void     cargarConfiguracionNVS();
void     guardarConfiguracionNVS();
void     inicializarAntenasPorDefecto();
void     cargarAntenasNVS();
void     guardarAntenasNVS();
void     aplicarAntenaActiva(uint8_t idAntena);
void     aplicarBandaActiva(uint8_t idxBanda);
void     inicializarReleMapPorDefecto();
void     cargarReleMapNVS();
void     guardarReleMapNVS();
void     aplicarReleDeAntena(uint8_t idAntena);
void     inicializarMotorCfgPorDefecto();
void     cargarMotorCfgNVS();
void     guardarMotorCfgNVS();
void     cargarWindConfigNVS();
void     guardarWindConfigNVS();

// --- Modo degradado ---
void     detectarFallos();
void     actualizarModoDegradado();
bool     motorDisponible(uint8_t motorId);
bool     encoderDisponible(uint8_t idEncoder);

// --- Config desde Maestro ---
void     procesarConfigMotor(const PayloadComando& cmd);
void     procesarConfigEncoder(const PayloadComando& cmd);
void     procesarNombreAntena(const PayloadComando& cmd);
void     procesarConfigRed(const PayloadComando& cmd);
void     procesarClaveAES(const PayloadComando& cmd);
void     procesarCalibracionPunto(const PayloadComando& cmd);
void     procesarReleMap(const PayloadComando& cmd);

// --- Tareas FreeRTOS ---
void     tareaComunicacionUDP(void* pvParameters);
void     tareaComandos(void* pvParameters);
void     tareaMotores(void* pvParameters);
void     tareaSensores(void* pvParameters);
void     tareaGPS(void* pvParameters);
void     tareaFinalesCarrera(void* pvParameters);
void     tareaViento(void* pvParameters);
void     tareaParking(void* pvParameters);
// ============================================================================
// DRIVER MCP23017
// ============================================================================
void mcpWriteReg(uint8_t addr, uint8_t reg, uint8_t val) {
    I2C_Expansores.beginTransmission(addr);
    I2C_Expansores.write(reg);
    I2C_Expansores.write(val);
    I2C_Expansores.endTransmission();
}

uint8_t mcpReadReg(uint8_t addr, uint8_t reg) {
    I2C_Expansores.beginTransmission(addr);
    I2C_Expansores.write(reg);
    I2C_Expansores.endTransmission(false);
    I2C_Expansores.requestFrom(addr, (uint8_t)1);
    return I2C_Expansores.available() ? I2C_Expansores.read() : 0xFF;
}

void inicializarMCP23017() {
    xSemaphoreTake(mutexI2C2, portMAX_DELAY);
    uint8_t addrs[2] = { MCP1_ADDR, MCP2_ADDR };
    for (int i = 0; i < 2; i++) {
        mcpWriteReg(addrs[i], MCP_IOCON, 0x44);
        mcpWriteReg(addrs[i], MCP_IODIRA, 0x00);
        mcpWriteReg(addrs[i], MCP_GPIOA, 0x07);
        mcpWriteReg(addrs[i], MCP_IODIRB, 0xFF);
        mcpWriteReg(addrs[i], MCP_GPPUB, 0xFF);
        mcpWriteReg(addrs[i], MCP_INTCONB, 0x00);
        mcpWriteReg(addrs[i], MCP_GPINTENB, 0xFF);
    }
    mcpWriteReg(MCP2_ADDR, MCP_GPIOA, 0x01);
    xSemaphoreGive(mutexI2C2);
}

// ============================================================================
// DRIVER TCA9555
// ============================================================================
void tca9555WriteReg(uint8_t reg, uint8_t val) {
    I2C_Expansores.beginTransmission(I2C_ADDR_TCA9555);
    I2C_Expansores.write(reg);
    I2C_Expansores.write(val);
    I2C_Expansores.endTransmission();
}

uint8_t tca9555ReadReg(uint8_t reg) {
    I2C_Expansores.beginTransmission(I2C_ADDR_TCA9555);
    I2C_Expansores.write(reg);
    I2C_Expansores.endTransmission(false);
    I2C_Expansores.requestFrom((uint8_t)I2C_ADDR_TCA9555, (uint8_t)1);
    return I2C_Expansores.available() ? I2C_Expansores.read() : 0xFF;
}

bool inicializarTCA9555() {
    xSemaphoreTake(mutexI2C2, portMAX_DELAY);
    I2C_Expansores.beginTransmission(I2C_ADDR_TCA9555);
    if (I2C_Expansores.endTransmission() != 0) {
        xSemaphoreGive(mutexI2C2);
        tca9555Ok = false;
        Serial.println("TCA9555 ERROR: no responde en 0x22");
        return false;
    }
    tca9555WriteReg(TCA9555_CONFIG0, 0x00);
    tca9555WriteReg(TCA9555_CONFIG1, 0xFF);
    tca9555WriteReg(TCA9555_OUTPUT0, 0x00);
    tca9555Ok = true;
    xSemaphoreGive(mutexI2C2);
    Serial.println("TCA9555 OK: 8 relés RF inicializados");
    return true;
}

void tca9555EscribirRele(uint8_t mascara) {
    if (!tca9555Ok) return;
    xSemaphoreTake(mutexI2C2, portMAX_DELAY);
    tca9555WriteReg(TCA9555_OUTPUT0, mascara);
    xSemaphoreGive(mutexI2C2);
}

uint8_t tca9555LeerRele() {
    if (!tca9555Ok) return 0;
    xSemaphoreTake(mutexI2C2, portMAX_DELAY);
    uint8_t estado = tca9555ReadReg(TCA9555_OUTPUT0);
    xSemaphoreGive(mutexI2C2);
    return estado;
}

// ============================================================================
// CONTROL DE MOTORES
// ============================================================================
void deshabilitarTodosMotores() {
    digitalWrite(PIN_MOTOR_STEP, LOW);
    xSemaphoreTake(mutexI2C2, portMAX_DELAY);
    uint8_t portA1 = mcpReadReg(MCP1_ADDR, MCP_GPIOA);
    portA1 |= 0x07;
    mcpWriteReg(MCP1_ADDR, MCP_GPIOA, portA1);
    uint8_t portA2 = mcpReadReg(MCP2_ADDR, MCP_GPIOA);
    portA2 |= 0x01;
    mcpWriteReg(MCP2_ADDR, MCP_GPIOA, portA2);
    xSemaphoreGive(mutexI2C2);
}

void seleccionarMotorYDireccion(uint8_t motorId, bool dirPositiva) {
    if (!motorDisponible(motorId)) return;
    xSemaphoreTake(mutexI2C2, portMAX_DELAY);
    uint8_t portA1 = mcpReadReg(MCP1_ADDR, MCP_GPIOA);
    uint8_t portA2 = mcpReadReg(MCP2_ADDR, MCP_GPIOA);
    portA1 |= 0x07;
    portA2 |= 0x01;
    bool invertir = motorCfg[motorId - 1].invertirDireccion;
    bool dirFinal = dirPositiva ^ invertir;
    if (motorId == 1) {
        portA1 &= ~(1 << 0);
        if (dirFinal) portA1 |= (1 << 3); else portA1 &= ~(1 << 3);
    } else if (motorId == 2) {
        portA1 &= ~(1 << 1);
        if (dirFinal) portA1 |= (1 << 4); else portA1 &= ~(1 << 4);
    } else if (motorId == 3) {
        portA1 &= ~(1 << 2);
        if (dirFinal) portA1 |= (1 << 5); else portA1 &= ~(1 << 5);
    } else if (motorId == 4) {
        portA2 &= ~(1 << 0);
        if (dirFinal) portA2 |= (1 << 1); else portA2 &= ~(1 << 1);
    }
    mcpWriteReg(MCP1_ADDR, MCP_GPIOA, portA1);
    mcpWriteReg(MCP2_ADDR, MCP_GPIOA, portA2);
    xSemaphoreGive(mutexI2C2);
    delayMicroseconds(10);
}

void aplicarMascaraMotores(uint8_t motores) {
    deshabilitarTodosMotores();
    for (uint8_t i = 0; i < 4; i++) {
        motorHabilitado[i] = (motores & (1 << i)) && motorCfg[i].habilitado;
    }
    Serial.printf("Motores habilitados: C1=%d C2=%d M3=%d M4=%d\n",
                  motorHabilitado[0], motorHabilitado[1],
                  motorHabilitado[2], motorHabilitado[3]);
}

int64_t pulsosPorVueltaSalida(uint8_t idx) {
    if (idx > 3) return 0;
    int64_t pasos = (int64_t)motorCfg[idx].pasosPorVueltaMotor;
    int64_t micro = (int64_t)motorCfg[idx].micropasos;
    int64_t ratio = (int64_t)motorCfg[idx].ratio;
    if (pasos <= 0 || micro <= 0 || ratio <= 0) return 0;
    return pasos * micro * ratio;
}

uint16_t periodoDesdeVelocidad(uint16_t pasosPorSegundo, uint16_t porDefecto) {
    if (pasosPorSegundo == 0) return porDefecto;
    uint32_t us = 1000000UL / pasosPorSegundo;
    if (us < STEP_PULSO_US_MIN) us = STEP_PULSO_US_MIN;
    if (us > STEP_PULSO_US_MAX) us = STEP_PULSO_US_MAX;
    return (uint16_t)us;
}

void generarPasoMotor(uint8_t motorId, int64_t pulsos, uint16_t usPulso) {
    if (pulsos == 0) return;
    if (!motorDisponible(motorId)) return;
    if (usPulso < STEP_PULSO_US_MIN) usPulso = STEP_PULSO_US_MIN;
    if (usPulso > STEP_PULSO_US_MAX) usPulso = STEP_PULSO_US_MAX;

    bool dirPositiva = (pulsos > 0);
    int64_t pulsosAbs = (pulsos > 0) ? pulsos : -pulsos;

    int64_t maxPulsos = 3 * pulsosPorVueltaSalida(motorId - 1);
    if (maxPulsos > 0 && pulsosAbs > maxPulsos) {
        Serial.printf("Motor %u: movimiento recortado de %lld a %lld pulsos\n",
                      motorId, (long long)pulsosAbs, (long long)maxPulsos);
        pulsosAbs = maxPulsos;
    }
    uint32_t nPulsos = (uint32_t)pulsosAbs;

    const int64_t PASOS_RAMPA = 200;
    uint16_t usCrucero  = periodoDesdeVelocidad(motorCfg[motorId - 1].velocidadMax, usPulso);
    uint16_t usArranque = periodoDesdeVelocidad(motorCfg[motorId - 1].velocidadMin, usCrucero);
    if (usArranque < usCrucero) usArranque = usCrucero;

    int64_t rampa = (int64_t)(nPulsos / 2);
    if (rampa > PASOS_RAMPA) rampa = PASOS_RAMPA;

    seleccionarMotorYDireccion(motorId, dirPositiva);

    for (uint32_t i = 0; i < nPulsos; i++) {
        if ((i & 0xFF) == 0) {
            esp_task_wdt_reset();
            if (abortarMovimiento || wdt.enlaceCaido()) break;
        }

        uint16_t us = usCrucero;
        if (rampa > 0) {
            int64_t k = -1;
            if ((int64_t)i < rampa)                             k = (int64_t)i;
            else if ((int64_t)i >= (int64_t)nPulsos - rampa)     k = (int64_t)nPulsos - 1 - (int64_t)i;
            if (k >= 0) {
                int32_t dif = (int32_t)usArranque - (int32_t)usCrucero;
                us = (uint16_t)((int32_t)usArranque - (dif * (int32_t)k) / (int32_t)rampa);
            }
        }

        digitalWrite(PIN_MOTOR_STEP, HIGH);
        delayMicroseconds(us / 2);
        digitalWrite(PIN_MOTOR_STEP, LOW);
        delayMicroseconds(us / 2);
    }
    digitalWrite(PIN_MOTOR_STEP, LOW);
    deshabilitarTodosMotores();
}

void moverMotorHacia(uint8_t motorId, int64_t targetCuentas) {
    if (!motorDisponible(motorId)) return;
    volatile int64_t* posPtr = encoders.punteroPosEje(motorId);
    if (!posPtr) return;

    int64_t posActual = encoders.leerPos(posPtr);
    int64_t backlash  = motorCfg[motorId - 1].backlash;
    uint16_t usPulso  = (motorId <= 2) ? 1000 : 500;

    int64_t delta = targetCuentas - posActual;
    if (llabs(delta) < 2) return;

    uint8_t  idxEnc      = EncoderManager::indiceEncoderEje(motorId);
    bool     encoderOk   = encoders.disponible(idxEnc);
    uint32_t cuentasV    = encoders.cuentasPorVueltaEje(idxEnc);
    int64_t  pulsosV     = pulsosPorVueltaSalida(motorId - 1);
    bool     lazoCerrado = encoderOk && cuentasV > 0 && pulsosV > 0;

    int64_t deltaPulsos;
    if (lazoCerrado) {
        deltaPulsos = (delta * pulsosV) / (int64_t)cuentasV;
    } else {
        deltaPulsos = delta;
    }
    if (deltaPulsos == 0) return;
    if (delta > 0) deltaPulsos += backlash;
    else           deltaPulsos -= backlash;

    estadoMotorActual = (motorId == 1) ? MOTOR_MOVIENDO_C1 :
                        (motorId == 2) ? MOTOR_MOVIENDO_C2 :
                        (motorId == 3) ? MOTOR_MOVIENDO_M3 : MOTOR_MOVIENDO_M4;

    generarPasoMotor(motorId, deltaPulsos, usPulso);

    if (!lazoCerrado) {
        encoders.sumarPos(posPtr, delta);
    } else {
        const int64_t BANDA_MUERTA = 4;
        for (uint8_t intento = 0; intento < 2; intento++) {
            int64_t error = targetCuentas - encoders.leerPos(posPtr);
            if (llabs(error) <= BANDA_MUERTA) break;
            if (abortarMovimiento || wdt.enlaceCaido()) break;
            int64_t corr = (error * pulsosV) / (int64_t)cuentasV;
            if (corr == 0) corr = (error > 0) ? 1 : -1;
            Serial.printf("Motor %u: error residual %lld cuentas -> corr %lld pulsos\n",
                          motorId, (long long)error, (long long)corr);
            generarPasoMotor(motorId, corr, usPulso);
        }
    }

    estadoMotorActual = MOTOR_IDLE;
}

void detenerMotores() {
    abortarMovimiento = true;
    digitalWrite(PIN_MOTOR_STEP, LOW);
    deshabilitarTodosMotores();
    estadoMotorActual = MOTOR_IDLE;
}

// ============================================================================
// SENSORES RAW (ADS1115, INA228, AHT20, BMP280)
// ============================================================================
void inicializarSensoresI2C() {
    xSemaphoreTake(mutexI2C1, portMAX_DELAY);

    if (adsRF.begin(I2C_ADDR_ADS_RF, &I2C_Sensores)) {
        adsRF.setGain(GAIN_TWOTHIRDS);
        adsRfOk = true;
    } else {
        flagsSistema |= FLAG_ADS_RF_ERROR;
        adsRfOk = false;
    }

    if (ina228.begin()) {
        ina228.setMaxCurrentShunt(INA228_MAX_CURRENT_A, INA228_SHUNT_MOHM / 1000.0f);
        ina228.setAccumulation(0);
        ina228.setAverage(INA228_64_SAMPLES);
        ina228.setBusVoltageConversionTime(INA228_1052_us);
        ina228.setShuntVoltageConversionTime(INA228_1052_us);
        inaOk = true;
    } else {
        flagsSistema |= FLAG_INA228_ERROR;
        inaOk = false;
    }

    if (aht20.begin(&I2C_Sensores)) climaOk = true;

    bool bmpOk = bmp280.begin(I2C_ADDR_BMP280, BMP280_CHIPID);
    if (!bmpOk) bmpOk = bmp280.begin(0x77, BMP280_CHIPID);
    if (bmpOk) {
        bmp280.setSampling(Adafruit_BMP280::MODE_NORMAL,
                           Adafruit_BMP280::SAMPLING_X2,
                           Adafruit_BMP280::SAMPLING_X16,
                           Adafruit_BMP280::FILTER_X16,
                           Adafruit_BMP280::STANDBY_MS_500);
    } else {
        climaOk = false;
        flagsSistema |= FLAG_CLIMA_ERROR;
    }

    xSemaphoreGive(mutexI2C1);
}

void leerINA228() {
    if (!inaOk) { inaValido = false; return; }
    xSemaphoreTake(mutexI2C1, portMAX_DELAY);
    inaVoltajeBus = ina228.getBusVoltage();
    inaCorriente  = ina228.getCurrent();
    inaPotencia   = ina228.getPower();
    inaTemp       = ina228.getTemperature();
    inaValido     = true;
    xSemaphoreGive(mutexI2C1);
}

void leerADS1115RF() {
    if (!adsRfOk) return;
    xSemaphoreTake(mutexI2C1, portMAX_DELAY);
    int16_t adcRoe = adsRF.readADC_SingleEnded(0);
    int16_t adcPwr = adsRF.readADC_SingleEnded(1);
    xSemaphoreGive(mutexI2C1);
    float vRoe = adsRF.computeVolts(adcRoe);
    float roeRaw = 1.0f + vRoe * 2.0f;
    roeFiltrada = roeFiltrada * 0.9f + roeRaw * 0.1f;
    float vPwr = adsRF.computeVolts(adcPwr);
    potenciaDirectaW = vPwr * 100.0f;
}

void leerClima() {
    if (!climaOk) return;
    xSemaphoreTake(mutexI2C1, portMAX_DELAY);
    sensors_event_t hum, temp;
    aht20.getEvent(&hum, &temp);
    tempAmb = temp.temperature;
    humAmb  = hum.relative_humidity;
    presAmb = bmp280.readPressure() / 100.0f;
    xSemaphoreGive(mutexI2C1);
}

void leerSensoresI2C() {
    leerINA228();
    leerADS1115RF();
    leerClima();
    if (inaValido) flagsSistema &= ~FLAG_INA228_ERROR;
    if (climaOk)   flagsSistema &= ~FLAG_CLIMA_ERROR;
}

// ============================================================================
// SETUP
// ============================================================================
void setup() {
    Serial.begin(115200);
    delay(100);
    Serial.println("\n=== CONTROLLER 9300 ARO/SAT - ESCLAVO v" VERSION_FIRMWARE " ===");

    pinMode(PIN_MOTOR_STEP, OUTPUT);
    digitalWrite(PIN_MOTOR_STEP, LOW);
    pinMode(PIN_MCP_INT, INPUT_PULLUP);
    pinMode(PIN_RESET_FISICO, INPUT_PULLUP);

    mutexI2C1     = xSemaphoreCreateMutex();
    mutexI2C2     = xSemaphoreCreateMutex();
    mutexEstado   = xSemaphoreCreateMutex();
    mutexCal      = xSemaphoreCreateMutex();
    colaComandos  = xQueueCreate(10, sizeof(PayloadComando));

    if (!mutexI2C1 || !mutexI2C2 || !mutexEstado || !mutexCal || !colaComandos) {
        Serial.println("ERROR CRÍTICO: no se pudieron crear los mutex/cola");
        while (true) { delay(1000); }
    }

    I2C_Sensores.begin(PIN_I2C1_SDA, PIN_I2C1_SCL, 400000);
    I2C_Expansores.begin(PIN_I2C2_SDA, PIN_I2C2_SCL, 400000);

    if (!LittleFS.begin(true)) Serial.println("ERROR: LittleFS no se pudo montar");
    else                        Serial.println("LittleFS montado");

    prefs.begin("esclavo9300", true);
    bool configurado = prefs.getBool("ok", false);
    prefs.end();

    if (!configurado) {
        Serial.println("Primera vez: inicializando valores por defecto");
        inicializarAntenasPorDefecto();
        guardarAntenasNVS();
        inicializarReleMapPorDefecto();
        guardarReleMapNVS();
        inicializarMotorCfgPorDefecto();
        guardarMotorCfgNVS();
        encoders.inicializarPorDefecto();
        prefs.begin("esclavo9300", false);
        prefs.putBytes("encoderCfg", encoders.cfg, sizeof(encoders.cfg));
        prefs.end();
        guardarConfiguracionNVS();
        guardarWindConfigNVS();
        prefs.begin("esclavo9300", false);
        prefs.putBool("ok", true);
        prefs.end();
    } else {
        cargarConfiguracionNVS();
        cargarAntenasNVS();
        cargarReleMapNVS();
        cargarMotorCfgNVS();
        prefs.begin("esclavo9300", true);
        size_t leido = prefs.getBytes("encoderCfg", encoders.cfg, sizeof(encoders.cfg));
        prefs.end();
        if (leido != sizeof(encoders.cfg)) {
            encoders.inicializarPorDefecto();
            prefs.begin("esclavo9300", false);
            prefs.putBytes("encoderCfg", encoders.cfg, sizeof(encoders.cfg));
            prefs.end();
        }
        cargarWindConfigNVS();
    }

    inicializarMCP23017();
    Serial.println("MCP23017 inicializados");
    inicializarTCA9555();

    encoders.begin(flagsSistema);
    Serial.println("8 encoders inicializados");

    aplicarMascaraMotores(antenas[antenaActiva].motores);

    brujulas.begin(&I2C_Sensores, &mutexI2C1, flagsSistema);
    finalesCarrera.begin(&I2C_Expansores, &mutexI2C2, flagsSistema);

    inicializarSensoresI2C();
    Serial.printf("INA228: fondo de escala %.2f A. Umbral sobrecorriente %.1f A%s\n",
                  (double)INA228_FONDO_ESCALA_A,
                  (double)UMBRAL_SOBRECORRIENTE_A,
                  (UMBRAL_SOBRECORRIENTE_A >= INA228_FONDO_ESCALA_A)
                      ? " (umbral por encima del fondo: fusibles de 9 A)"
                      : " (protección activa)");

    sc16Viento = new SC16IS752(I2C_Expansores,
                               I2C_ADDR_SC16IS752_DEFECTO,
                               0,
                               &mutexI2C2);
    if (sc16Viento && sc16Viento->begin(9600)) {
        Serial.println("SC16IS752 viento OK (9600 8N1)");
    } else {
        Serial.println("SC16IS752 viento: ERROR (comprueba el bus I2C2 y el módulo)");
        flagsSistema |= FLAG_WIND_SENSOR_ERROR;
    }

    viento.begin(sc16Viento, WIND_MODBUS_ADDR_DEFECTO);

    gps.begin(&Serial1, PIN_GPS_RX, PIN_GPS_TX, 9600, flagsSistema);

    if (!wdt.begin(WDT_TIMEOUT_S,
                   WATCHDOG_ESCLAVO_TIMEOUT_MS,
                   PARKING_TIMEOUT_ENLACE_MS)) {
        Serial.println("ERROR: Task WDT no inicializado");
    } else {
        Serial.printf("Task WDT OK (%u s). Watchdog enlace: %u ms, parking %u ms\n",
                      (unsigned)wdt.wdtTimeoutS(),
                      (unsigned)wdt.timeoutEnlaceMs(),
                      (unsigned)wdt.timeoutParkingMs());
    }

    parking.begin(windLimiteParkingKmh,
                  windLimiteDesparkingKmh,
                  windToleranciaDeg);
    Serial.printf("Parking: parking %.0f km/h, desparking %.0f km/h, tolerancia %.0f°\n",
                  (double)windLimiteParkingKmh,
                  (double)windLimiteDesparkingKmh,
                  (double)windToleranciaDeg);

    cargarPerfilLittleFS(perfilCalActivo);

    wdt.actualizarFlag(flagsSistema);
    parking.actualizarFlags(flagsSistema);
    finalesCarrera.aplicarFlags(flagsSistema);
    encoders.actualizarFlags(flagsSistema);

    prefs.begin("esclavo9300", true);
    String ssid = prefs.getString("ssid", "");
    String pass = prefs.getString("pass", "");
    prefs.end();

    if (ssid.length() > 0) {
        WiFi.mode(WIFI_STA);
        WiFi.setSleep(false);
        WiFi.begin(ssid.c_str(), pass.c_str());
        unsigned long tW = millis();
        while (WiFi.status() != WL_CONNECTED && millis() - tW < 15000) delay(200);
        if (WiFi.status() == WL_CONNECTED) {
            Serial.printf("WiFi STA OK. IP: %s\n",
                          WiFi.localIP().toString().c_str());
            udp.begin(puertoActivo);
        } else {
            Serial.println("ERROR: WiFi STA no conectado");
        }
    } else {
        Serial.println("ADVERTENCIA: SSID no configurado");
    }

    xTaskCreatePinnedToCore(tareaComunicacionUDP, "UDP_ESCLAVO", 6144, NULL, 5, NULL, 1);
    xTaskCreatePinnedToCore(tareaComandos,       "COLA_CMD",    8192, NULL, 4, NULL, 1);
    xTaskCreatePinnedToCore(tareaMotores,        "MOTORES",     4096, NULL, 4, NULL, 1);
    xTaskCreatePinnedToCore(tareaFinalesCarrera, "FC_MCP",      4096, NULL, 4, NULL, 1);
    xTaskCreatePinnedToCore(tareaParking,        "PARKING",     4096, NULL, 3, NULL, 1);
    xTaskCreatePinnedToCore(tareaSensores,       "SENSORES",    6144, NULL, 3, NULL, 0);
    xTaskCreatePinnedToCore(tareaGPS,            "GPS",         4096, NULL, 2, NULL, 0);
    xTaskCreatePinnedToCore(tareaViento,         "VIENTO",      4096, NULL, 2, NULL, 0);

    Serial.println("=== ESCLAVO INICIADO ===");
}
// ============================================================================
// TRANSPORTE UDP, CALIBRACIÓN, AUTOTUNE, NVS Y TAREAS
// ============================================================================

// ============================================================================
// CRIPTOGRAFÍA Y TRANSPORTE UDP
// ============================================================================
uint32_t calcularCRC32(const uint8_t* datos, size_t len) {
    uint32_t crc = 0xFFFFFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= datos[i];
        for (int j = 0; j < 8; j++) {
            crc = (crc & 1) ? ((crc >> 1) ^ 0xEDB88320) : (crc >> 1);
        }
    }
    return ~crc;
}

bool descifrarPaqueteGCM(const uint8_t* in, size_t len, uint8_t* out) {
    uint8_t iv[TAMANO_IV_GCM];
    memcpy(iv, in, TAMANO_IV_GCM);
    mbedtls_gcm_context gcm;
    mbedtls_gcm_init(&gcm);
    mbedtls_gcm_setkey(&gcm, MBEDTLS_CIPHER_ID_AES, claveAES, 256);
    int ret = mbedtls_gcm_auth_decrypt(&gcm, len, iv, TAMANO_IV_GCM, NULL, 0,
                                       in + TAMANO_IV_GCM + len, TAMANO_TAG_GCM,
                                       in + TAMANO_IV_GCM, out);
    mbedtls_gcm_free(&gcm);
    return (ret == 0);
}

void cifrarYEnviarTrama(const uint8_t* payload, size_t len) {
    if (modoConfiguracionAP) return;
    if (WiFi.status() != WL_CONNECTED) return;
    if (ipMaestro == IPAddress(0, 0, 0, 0)) return;
    if (len + TAMANO_IV_GCM + TAMANO_TAG_GCM > TAMANO_PAQUETE_UDP_MAX) return;

    uint8_t pkt[TAMANO_PAQUETE_UDP_MAX];
    uint8_t iv[TAMANO_IV_GCM];
    esp_fill_random(iv, TAMANO_IV_GCM);
    memcpy(pkt, iv, TAMANO_IV_GCM);

    mbedtls_gcm_context gcm;
    mbedtls_gcm_init(&gcm);
    mbedtls_gcm_setkey(&gcm, MBEDTLS_CIPHER_ID_AES, claveAES, 256);
    mbedtls_gcm_crypt_and_tag(&gcm, MBEDTLS_GCM_ENCRYPT, len, iv, TAMANO_IV_GCM,
                              NULL, 0, payload, pkt + TAMANO_IV_GCM,
                              TAMANO_TAG_GCM, pkt + TAMANO_IV_GCM + len);
    mbedtls_gcm_free(&gcm);

    xSemaphoreTake(mutexEstado, portMAX_DELAY);
    if (udp.beginPacket(ipMaestro, puertoMaestro)) {
        udp.write(pkt, TAMANO_IV_GCM + len + TAMANO_TAG_GCM);
        udp.endPacket();
    }
    xSemaphoreGive(mutexEstado);
}

// ============================================================================
// ENVÍO DE TRAMAS
// ============================================================================
void enviarTramaA() {
    PayloadTramaA trama;
    memset(&trama, 0, sizeof(trama));
    trama.idTrama            = TRAMA_SISTEMA_A;
    trama.estado_motor       = estadoMotorActual;
    trama.flags_sistema      = flagsSistema;
    trama.angulo_brujula     = brujulas.azimutActual;
    trama.angulo_elevacion   = brujulas.elevacionActual;
    trama.pos_C1_eje         = encoders.leerPos(&encoders.posEjeC1);
    trama.pos_C2_eje         = encoders.leerPos(&encoders.posEjeC2);
    trama.pos_M3_eje         = encoders.leerPos(&encoders.posEjeM3);
    trama.pos_M4_eje         = encoders.leerPos(&encoders.posEjeM4);
    trama.roe                = roeFiltrada;
    trama.potencia           = potenciaDirectaW;
    trama.ina_voltaje_bus    = inaVoltajeBus;
    trama.ina_corriente      = inaCorriente;
    trama.ina_potencia       = inaPotencia;
    trama.ina_temp           = inaTemp;
    trama.ina_valido         = inaValido ? 1 : 0;
    trama.temp               = tempAmb;
    trama.humedad            = humAmb;
    trama.presion            = presAmb;
    trama.antenaActiva       = antenaActiva;
    trama.bandaActiva        = bandaActiva;
    trama.cuentasPorVueltaC1 = encoders.cuentasPorVueltaEje(2);
    trama.cuentasPorVueltaC2 = encoders.cuentasPorVueltaEje(3);
    trama.cuentasPorVueltaM3 = encoders.cuentasPorVueltaEje(7);
    trama.cuentasPorVueltaM4 = encoders.cuentasPorVueltaEje(5);

    // --- v1.0.17: viento y parking ---
    EstadisticasViento ew = viento.estadisticas();
    trama.wind_speed_kmh_x10 = (uint16_t)(ew.velocidadKmh * 10.0f + 0.5f);
    trama.wind_dir_deg_x10   = (uint16_t)(ew.direccionMediaDeg * 10.0f + 0.5f);
    trama.wind_bearing       = 0;   // el módulo no expone bearing en el manager
    trama.wind_beaufort      = 0;
    trama.wind_valid         = viento.datosFrescos() ? 1 : 0;
    trama.parking_state      = (uint8_t)parking.estado();
    trama.parking_motivo     = (uint8_t)parking.motivo();
    trama.heat_on            = viento.calefactorActivo() ? 1 : 0;

    // --- v1.0.18: perfil de calibración activo ---
    trama.perfilActivo       = perfilCalActivo;   // 0..4 (Perfil 1..5)

    memset(trama.reservado, 0, sizeof(trama.reservado));

    cifrarYEnviarTrama((const uint8_t*)&trama, sizeof(trama));
}

void enviarTramaB() {
    PayloadTramaB trama;
    gps.obtenerTramaB(trama);   // v1.0.18: ya rellena dia/mes/anio
    cifrarYEnviarTrama((const uint8_t*)&trama, sizeof(trama));
}

void enviarTramaCalibracion(uint8_t banda, uint8_t punto) {
    if (banda >= NUM_BANDAS_HF || punto >= PUNTOS_POR_BANDA) return;
    PayloadCalibracion trama;
    trama.idTrama   = TRAMA_CALIBRACION;
    trama.banda     = banda;
    trama.punto     = punto;
    trama.reservado = 0;
    xSemaphoreTake(mutexCal, portMAX_DELAY);
    trama.pulsoC1 = matrizCal[banda][punto].pulsoC1;
    trama.pulsoC2 = matrizCal[banda][punto].pulsoC2;
    xSemaphoreGive(mutexCal);
    cifrarYEnviarTrama((const uint8_t*)&trama, sizeof(trama));
}

void enviarTramaReleMap() {
    PayloadReleMap trama;
    trama.idTrama      = TRAMA_RELE_MAP;
    trama.antenaActiva = antenaActiva;
    memcpy(trama.releMap, releMapAntena, MAX_ANTENAS);
    cifrarYEnviarTrama((const uint8_t*)&trama, sizeof(trama));
}

void enviarTramaConfigAck(uint8_t comando, uint8_t estado, uint16_t detalle) {
    PayloadConfigAck trama;
    trama.idTrama = TRAMA_CONFIG_ACK;
    trama.comando = comando;
    trama.estado  = estado;
    trama.detalle = detalle;
    cifrarYEnviarTrama((const uint8_t*)&trama, sizeof(trama));
}

void enviarTramaWindStatus() {
    PayloadWindStatus ws;
    memset(&ws, 0, sizeof(ws));
    ws.idTrama        = TRAMA_WIND_STATUS;
    ws.wind_valid     = viento.datosFrescos() ? 1 : 0;
    EstadisticasViento ew = viento.estadisticas();
    ws.wind_speed_kmh_x10 = (uint16_t)(ew.velocidadKmh * 10.0f + 0.5f);
    ws.wind_dir_deg_x10   = (uint16_t)(ew.direccionMediaDeg * 10.0f + 0.5f);
    ws.wind_bearing   = 0;
    ws.parking_state  = (uint8_t)parking.estado();
    ws.parking_motivo = (uint8_t)parking.motivo();
    ws.wind_limit_kmh = (uint16_t)(parking.umbralParkingKmh() + 0.5f);
    memset(ws.reservado, 0, sizeof(ws.reservado));
    cifrarYEnviarTrama((const uint8_t*)&ws, sizeof(ws));
}

void enviarConfigMotores() {
    PayloadMotorConfigCompleta trama;
    memset(&trama, 0, sizeof(trama));
    trama.idTrama = TRAMA_MOTOR_CONFIG;
    for (int i = 0; i < 4; i++) trama.motores[i] = motorCfg[i];
    cifrarYEnviarTrama((const uint8_t*)&trama, sizeof(trama));
}

void enviarConfigEncoders() {
    PayloadEncoderConfigCompleta trama;
    memset(&trama, 0, sizeof(trama));
    trama.idTrama = TRAMA_ENCODER_CONFIG;
    for (int i = 0; i < 8; i++) trama.encoders[i] = encoders.cfg[i];
    cifrarYEnviarTrama((const uint8_t*)&trama, sizeof(trama));
}

// ============================================================================
// CALIBRACIÓN DEL SPLINE CÚBICO
// ============================================================================
int identificarBanda(uint64_t freqHz) {
    for (int b = 0; b < NUM_BANDAS_HF; b++) {
        if (freqHz >= BANDAS_HF_ACTIVAS[b].fMin && freqHz <= BANDAS_HF_ACTIVAS[b].fMax)
            return b;
    }
    int mejorB = 0;
    uint64_t minDist = UINT64_MAX;
    for (int b = 0; b < NUM_BANDAS_HF; b++) {
        uint64_t centro = (BANDAS_HF_ACTIVAS[b].fMin + BANDAS_HF_ACTIVAS[b].fMax) / 2;
        uint64_t d = (freqHz > centro) ? (freqHz - centro) : (centro - freqHz);
        if (d < minDist) { minDist = d; mejorB = b; }
    }
    return mejorB;
}

void inicializarTablaPorDefecto() {
    for (int b = 0; b < NUM_BANDAS_HF; b++) {
        uint64_t paso = (BANDAS_HF_ACTIVAS[b].fMax - BANDAS_HF_ACTIVAS[b].fMin) /
                        (PUNTOS_POR_BANDA - 1);
        if (paso == 0) paso = 1;
        for (int p = 0; p < PUNTOS_POR_BANDA; p++) {
            matrizCal[b][p].frecuenciaHz = BANDAS_HF_ACTIVAS[b].fMin + p * paso;
            matrizCal[b][p].pulsoC1      = 0;
            matrizCal[b][p].pulsoC2      = 0;
        }
    }
}

void guardarPerfilLittleFS(uint8_t idPerfil) {
    if (idPerfil >= NUM_PERFILES_CAL) idPerfil = 0;
    char ruta[24];
    snprintf(ruta, sizeof(ruta), "/perfil_%u.bin", idPerfil);
    File f = LittleFS.open(ruta, "w");
    if (f) { f.write((uint8_t*)matrizCal, sizeof(matrizCal)); f.close(); }
}

void cargarPerfilLittleFS(uint8_t idPerfil) {
    if (idPerfil >= NUM_PERFILES_CAL) idPerfil = 0;
    perfilCalActivo = idPerfil;
    char ruta[24];
    snprintf(ruta, sizeof(ruta), "/perfil_%u.bin", idPerfil);
    if (LittleFS.exists(ruta)) {
        File f = LittleFS.open(ruta, "r");
        if (f && f.size() == sizeof(matrizCal)) {
            f.read((uint8_t*)matrizCal, sizeof(matrizCal));
            f.close();
            return;
        }
        if (f) f.close();
    }
    inicializarTablaPorDefecto();
}

// Spline cúbico natural. float (HW-accelerated en ESP32-S3).
int64_t interpolarSplineCubico(int b, uint64_t freqHz, bool esC1) {
    const int n = PUNTOS_POR_BANDA - 1;
    float x[PUNTOS_POR_BANDA], y[PUNTOS_POR_BANDA];
    float h[PUNTOS_POR_BANDA], alpha[PUNTOS_POR_BANDA];
    float l[PUNTOS_POR_BANDA], mu[PUNTOS_POR_BANDA], z[PUNTOS_POR_BANDA];
    float c[PUNTOS_POR_BANDA], b_coef[PUNTOS_POR_BANDA], d_coef[PUNTOS_POR_BANDA];

    xSemaphoreTake(mutexCal, portMAX_DELAY);
    for (int i = 0; i <= n; i++) {
        x[i] = (float)matrizCal[b][i].frecuenciaHz;
        y[i] = (float)(esC1 ? matrizCal[b][i].pulsoC1 : matrizCal[b][i].pulsoC2);
    }
    xSemaphoreGive(mutexCal);

    if (freqHz <= (uint64_t)x[0]) return (int64_t)llroundf(y[0]);
    if (freqHz >= (uint64_t)x[n]) return (int64_t)llroundf(y[n]);

    for (int i = 0; i < n; i++) {
        h[i] = x[i+1] - x[i];
        if (h[i] <= 0.0f) h[i] = 1.0f;
    }
    for (int i = 1; i < n; i++) {
        alpha[i] = (3.0f/h[i])*(y[i+1]-y[i]) - (3.0f/h[i-1])*(y[i]-y[i-1]);
    }
    l[0]=1.0f; mu[0]=0.0f; z[0]=0.0f;
    for (int i = 1; i < n; i++) {
        l[i]  = 2.0f*(x[i+1]-x[i-1]) - h[i-1]*mu[i-1];
        mu[i] = h[i]/l[i];
        z[i]  = (alpha[i] - h[i-1]*z[i-1])/l[i];
    }
    l[n]=1.0f; z[n]=0.0f; c[n]=0.0f;
    for (int j = n-1; j >= 0; j--) {
        c[j]      = z[j] - mu[j]*c[j+1];
        b_coef[j] = (y[j+1]-y[j])/h[j] - h[j]*(c[j+1]+2.0f*c[j])/3.0f;
        d_coef[j] = (c[j+1]-c[j])/(3.0f*h[j]);
    }
    int idx = 0;
    for (int i = 0; i < n; i++) {
        if (freqHz >= (uint64_t)x[i] && freqHz <= (uint64_t)x[i+1]) { idx = i; break; }
    }
    float dx  = (float)freqHz - x[idx];
    float res = y[idx] + b_coef[idx]*dx + c[idx]*dx*dx + d_coef[idx]*dx*dx*dx;
    return (int64_t)llroundf(res);
}

void actualizarPuntoEnTabla(uint64_t freqHz, int64_t c1, int64_t c2) {
    int b = identificarBanda(freqHz);
    int mejorIdx = 0;
    uint64_t minDiff = UINT64_MAX;

    xSemaphoreTake(mutexCal, portMAX_DELAY);
    for (int i = 0; i < PUNTOS_POR_BANDA; i++) {
        uint64_t fi = matrizCal[b][i].frecuenciaHz;
        uint64_t d  = (freqHz > fi) ? (freqHz - fi) : (fi - freqHz);
        if (d < minDiff) { minDiff = d; mejorIdx = i; }
    }
    matrizCal[b][mejorIdx].pulsoC1 = c1;
    matrizCal[b][mejorIdx].pulsoC2 = c2;
    xSemaphoreGive(mutexCal);

    guardarPerfilLittleFS(perfilCalActivo);
    enviarTramaCalibracion((uint8_t)b, (uint8_t)mejorIdx);
}

// ============================================================================
// ACCIONES DE ALTO NIVEL (calibración brújula, autotune, homing, guardar)
// ============================================================================
void ejecutarCalibracionBrujula() {
    if (!brujulas.bnoAzOk || !brujulas.bnoElOk) return;
    if (estadoMotorActual != MOTOR_IDLE) return;
    estadoMotorActual = MOTOR_CALIBRANDO;

    int64_t cuentasRevM3 = (int64_t)encoders.cuentasPorVueltaEje(
        EncoderManager::indiceEncoderEje(3));
    if (cuentasRevM3 <= 0) cuentasRevM3 = 1;
    int64_t inicioM3 = encoders.leerPos(&encoders.posEjeM3);
    moverMotorHacia(3, inicioM3 + 2 * cuentasRevM3);
    esp_task_wdt_reset();
    moverMotorHacia(3, inicioM3 - 2 * cuentasRevM3);
    esp_task_wdt_reset();
    moverMotorHacia(3, inicioM3);

    int64_t cuentasRevM4 = (int64_t)encoders.cuentasPorVueltaEje(
        EncoderManager::indiceEncoderEje(4));
    if (cuentasRevM4 <= 0) cuentasRevM4 = 1;
    int64_t inicioM4 = encoders.leerPos(&encoders.posEjeM4);
    moverMotorHacia(4, inicioM4 + cuentasRevM4 / 4);
    moverMotorHacia(4, inicioM4);

    estadoMotorActual = MOTOR_IDLE;
}

// --- Autotune dorado (heredado de v1.0.16) ---
static float medirRoeMediana() {
    float m[AT_MEDIDAS_POR_PUNTO];
    for (int i = 0; i < AT_MEDIDAS_POR_PUNTO; i++) {
        leerADS1115RF();
        m[i] = roeFiltrada;
        vTaskDelay(pdMS_TO_TICKS(AT_ESPERA_ENTRE_MEDIDAS_MS));
    }
    for (int i = 1; i < AT_MEDIDAS_POR_PUNTO; i++) {
        float x = m[i];
        int j = i - 1;
        while (j >= 0 && m[j] > x) { m[j + 1] = m[j]; j--; }
        m[j + 1] = x;
    }
    return m[AT_MEDIDAS_POR_PUNTO / 2];
}

static float medirRoeEn(uint8_t motorId, int64_t posicion) {
    moverMotorHacia(motorId, posicion);
    vTaskDelay(pdMS_TO_TICKS(AT_ESPERA_ESTABILIZACION_MS));
    return medirRoeMediana();
}

static int64_t buscarDorada1D(uint8_t motorId, int64_t& a, int64_t& b,
                              int maxIter, int64_t tol) {
    const float invPhi = 1.0f / AT_PHI;
    int64_t c = b - (int64_t)((float)(b - a) * invPhi);
    int64_t d = a + (int64_t)((float)(b - a) * invPhi);
    float fc = medirRoeEn(motorId, c);
    float fd = medirRoeEn(motorId, d);

    for (int i = 0; i < maxIter && (b - a) > tol; i++) {
        if (fc < fd) {
            b = d; d = c; fd = fc;
            c = b - (int64_t)((float)(b - a) * invPhi);
            fc = medirRoeEn(motorId, c);
        } else {
            a = c; c = d; fc = fd;
            d = a + (int64_t)((float)(b - a) * invPhi);
            fd = medirRoeEn(motorId, d);
        }
        if (abortarMovimiento || wdt.enlaceCaido()) break;
        if (fc < AT_ROE_EXITO && fd < AT_ROE_EXITO) break;
    }
    return (fc < fd) ? c : d;
}

static int64_t coarseScanC1(int64_t centro) {
    const int n = AT_COARSE_PUNTOS_C1;
    const int mitad = n / 2;
    float mejorRoe = 1e9f;
    int64_t mejorPos = centro;
    for (int i = 0; i < n; i++) {
        int64_t pos = centro + (int64_t)(i - mitad) * AT_COARSE_PASO_C1;
        float r = medirRoeEn(1, pos);
        if (r < mejorRoe - 0.01f ||
            (fabsf(r - mejorRoe) < 0.01f &&
             llabs(pos - centro) < llabs(mejorPos - centro))) {
            mejorRoe = r;
            mejorPos = pos;
        }
        if (abortarMovimiento || wdt.enlaceCaido()) break;
    }
    moverMotorHacia(1, mejorPos);
    return mejorPos;
}

void ejecutarAutotune() {
    if (modoAntenaActivo != MODO_ARO_HF) return;
    if (!antenaPuedeSintonizar(antenaActiva)) return;
    if (estadoMotorActual != MOTOR_IDLE) return;

    if (!adsRfOk) {
        Serial.println("AUTOTUNE: ADS1115 RF no disponible, abortando");
        return;
    }
    bool potenciaOk = false;
    for (int i = 0; i < AT_POTENCIA_LECTURAS; i++) {
        leerADS1115RF();
        if (potenciaDirectaW > AT_POTENCIA_MIN_W) { potenciaOk = true; break; }
        vTaskDelay(pdMS_TO_TICKS(200));
    }
    if (!potenciaOk) {
        Serial.println("AUTOTUNE: sin RF detectada. Activa TX manualmente.");
        return;
    }

    estadoMotorActual = MOTOR_AUTOTUNE;
    esp_task_wdt_reset();

    int64_t posCentroC1 = encoders.leerPos(&encoders.posEjeC1);
    int64_t posCentroC2 = encoders.leerPos(&encoders.posEjeC2);
    Serial.printf("AUTOTUNE: inicio C1=%lld C2=%lld ROE=%.2f\n",
                  (long long)posCentroC1, (long long)posCentroC2, roeFiltrada);

    int64_t posOptC1 = coarseScanC1(posCentroC1);
    float roeOpt = medirRoeEn(1, posOptC1);
    Serial.printf("AUTOTUNE: coarse C1 -> %lld (ROE=%.2f)\n",
                  (long long)posOptC1, roeOpt);

    int64_t deltaC1 = (int64_t)AT_COARSE_PASO_C1 * (AT_COARSE_PUNTOS_C1 / 2);
    if (posOptC1 <= posCentroC1 - deltaC1 + AT_COARSE_PASO_C1) deltaC1 += 1000;
    else if (posOptC1 >= posCentroC1 + deltaC1 - AT_COARSE_PASO_C1) deltaC1 += 1000;

    int64_t aC1 = posOptC1 - deltaC1;
    int64_t bC1 = posOptC1 + deltaC1;
    int64_t posFinalC1 = buscarDorada1D(1, aC1, bC1,
                                        AT_DORADA_ITER_MAX, AT_DORADA_TOL_CUENTAS);
    float roeC1 = medirRoeEn(1, posFinalC1);
    Serial.printf("AUTOTUNE: dorada C1 -> %lld (ROE=%.2f)\n",
                  (long long)posFinalC1, roeC1);

    float roeAnterior = roeC1;
    float roeActual   = roeC1;
    int64_t posFinalC2 = posCentroC2;

    for (int alt = 0; alt < AT_ALTERNANCIAS_MAX; alt++) {
        if (roeActual < AT_ROE_EXITO) { Serial.println("AUTOTUNE: ROE objetivo"); break; }
        if (abortarMovimiento || wdt.enlaceCaido()) break;

        int64_t aC2 = encoders.leerPos(&encoders.posEjeC2) - 250;
        int64_t bC2 = encoders.leerPos(&encoders.posEjeC2) + 250;
        posFinalC2 = buscarDorada1D(2, aC2, bC2,
                                    AT_DORADA_ITER_MAX, AT_DORADA_TOL_CUENTAS);
        float roeC2 = medirRoeEn(2, posFinalC2);

        int64_t aC1b = posFinalC1 - 200;
        int64_t bC1b = posFinalC1 + 200;
        posFinalC1 = buscarDorada1D(1, aC1b, bC1b,
                                    AT_DORADA_ITER_MAX, AT_DORADA_TOL_CUENTAS);
        float roeC1b = medirRoeEn(1, posFinalC1);

        roeAnterior = roeActual;
        roeActual   = (roeC1b < roeC2) ? roeC1b : roeC2;
        float mejora = (roeAnterior - roeActual) / roeAnterior;
        Serial.printf("AUTOTUNE: alt%d C1=%lld C2=%lld ROE=%.2f (mejora %.1f%%)\n",
                      alt, (long long)posFinalC1, (long long)posFinalC2,
                      roeActual, mejora * 100.0f);

        if (mejora < AT_ROE_PARADA_REL) break;
        esp_task_wdt_reset();
    }

    moverMotorHacia(1, posFinalC1);
    moverMotorHacia(2, posFinalC2);
    vTaskDelay(pdMS_TO_TICKS(AT_ESPERA_ESTABILIZACION_MS));

    float roeFinal = medirRoeMediana();
    Serial.printf("AUTOTUNE: FIN C1=%lld C2=%lld ROE=%.2f\n",
                  (long long)posFinalC1, (long long)posFinalC2, roeFinal);

    actualizarPuntoEnTabla(frecuenciaActual, posFinalC1, posFinalC2);
    estadoMotorActual = MOTOR_IDLE;
}

void ejecutarHoming(uint8_t motorId) {
    if (motorId < HOMING_EJE_C1 || motorId > HOMING_EJE_M4_ELEVACION) {
        Serial.printf("HOMING: selector de eje inválido (%u)\n",
                      (unsigned)motorId);
        return;
    }
    if (estadoMotorActual != MOTOR_IDLE) {
        Serial.println("HOMING: eje ocupado; solicitud rechazada");
        return;
    }
    if (!motorHabilitado[motorId - 1]) {
        Serial.printf("HOMING: motor %u deshabilitado; solicitud rechazada\n",
                      (unsigned)motorId);
        return;
    }

    estadoMotorActual = MOTOR_HOMING;
    bool finalCarreraAlcanzado = false;
    for (int i = 0; i < 100; i++) {
        if (abortarMovimiento || wdt.enlaceCaido()) break;
        esp_task_wdt_reset();
        generarPasoMotor(motorId, -100, 1000);
        vTaskDelay(pdMS_TO_TICKS(50));
        finalesCarrera.leer(flagsSistema);
        if (finalesCarrera.fcDeMotor(motorId)) {
            finalCarreraAlcanzado = true;
            break;
        }
    }

    if (finalCarreraAlcanzado) {
        encoders.reiniciarPosicionesMotor(motorId);
        Serial.printf("HOMING: motor %u referenciado correctamente\n",
                      (unsigned)motorId);
    } else {
        Serial.printf("HOMING: motor %u no alcanzó el final de carrera; "
                      "posición conservada\n", (unsigned)motorId);
    }
    estadoMotorActual = MOTOR_IDLE;
}

void ejecutarGuardar() {
    guardarPerfilLittleFS(perfilCalActivo);
    guardarAntenasNVS();
    guardarConfiguracionNVS();
    guardarMotorCfgNVS();
    prefs.begin("esclavo9300", false);
    prefs.putBytes("encoderCfg", encoders.cfg, sizeof(encoders.cfg));
    prefs.end();
    guardarReleMapNVS();
    guardarWindConfigNVS();
}
// ============================================================================
// NVS: ANTENAS
// ============================================================================
void inicializarAntenasPorDefecto() {
    memset(&antenas[0], 0, sizeof(Antena));
    strncpy(antenas[0].nombreCustom, "Aro HF", MAX_NOMBRE_ANTENA - 1);
    antenas[0].tipo = TIPO_ANTENA_ARO;
    antenas[0].motores = MOTOR_C1 | MOTOR_C2 | MOTOR_M3;
    antenas[0].fija = 1;
    antenas[0].bandasActivas = 0x00001FF8UL;

    memset(&antenas[1], 0, sizeof(Antena));
    strncpy(antenas[1].nombreCustom, "Dipolo", MAX_NOMBRE_ANTENA - 1);
    antenas[1].tipo = TIPO_ANTENA_DIPOLO;
    antenas[1].motores = MOTOR_M3;
    antenas[1].fija = 1;
    antenas[1].bandasActivas = (1UL<<2)|(1UL<<3)|(1UL<<5)|(1UL<<7)|(1UL<<12);

    memset(&antenas[2], 0, sizeof(Antena));
    strncpy(antenas[2].nombreCustom, "Yagi", MAX_NOMBRE_ANTENA - 1);
    antenas[2].tipo = TIPO_ANTENA_YAGI;
    antenas[2].motores = MOTOR_M3 | MOTOR_M4;
    antenas[2].fija = 1;
    antenas[2].bandasActivas = 0x00FFE000UL;

    memset(&antenas[3], 0, sizeof(Antena));
    strncpy(antenas[3].nombreCustom, "Vertical", MAX_NOMBRE_ANTENA - 1);
    antenas[3].tipo = TIPO_ANTENA_VERTICAL;
    antenas[3].motores = 0;
    antenas[3].fija = 1;
    antenas[3].bandasActivas = (1UL<<3)|(1UL<<5)|(1UL<<7)|(1UL<<9)|(1UL<<12);

    for (uint8_t i = NUM_ANTENAS_FIJAS; i < MAX_ANTENAS; i++) {
        memset(&antenas[i], 0, sizeof(Antena));
        strncpy(antenas[i].nombreCustom, "Sin nombre", MAX_NOMBRE_ANTENA - 1);
        antenas[i].tipo = TIPO_ANTENA_OTRA;
        antenas[i].motores = 0;
        antenas[i].fija = 0;
        antenas[i].bandasActivas = 0;
    }
    antenaActiva = 0;
    bandaActiva = 7;
}

void cargarAntenasNVS() {
    prefs.begin("esclavo9300", true);
    size_t leido = prefs.getBytes("antenas", antenas, sizeof(antenas));
    antenaActiva = prefs.getUChar("ant_activa", 0);
    bandaActiva  = prefs.getUChar("bnd_activa", 7);
    prefs.end();
    if (antenaActiva >= MAX_ANTENAS) antenaActiva = 0;
    if (bandaActiva >= NUM_BANDAS_TOTALES) bandaActiva = 7;
    if (leido != sizeof(antenas)) { inicializarAntenasPorDefecto(); guardarAntenasNVS(); }
}

void guardarAntenasNVS() {
    prefs.begin("esclavo9300", false);
    prefs.putBytes("antenas", antenas, sizeof(antenas));
    prefs.putUChar("ant_activa", antenaActiva);
    prefs.putUChar("bnd_activa", bandaActiva);
    prefs.end();
}

void aplicarAntenaActiva(uint8_t idAntena) {
    if (idAntena >= MAX_ANTENAS) return;
    antenaActiva = idAntena;
    guardarAntenasNVS();
    if (antenas[idAntena].tipo == TIPO_ANTENA_ARO) modoAntenaActivo = MODO_ARO_HF;
    else if (antenas[idAntena].tipo == TIPO_ANTENA_YAGI) modoAntenaActivo = MODO_SATELITE_AZEL;
    else modoAntenaActivo = MODO_ARO_HF;
    aplicarMascaraMotores(antenas[idAntena].motores);
    aplicarReleDeAntena(idAntena);
}

void aplicarBandaActiva(uint8_t idxBanda) {
    if (idxBanda >= NUM_BANDAS_TOTALES) return;
    bandaActiva = idxBanda;
    if (!bandaActivaEnAntena(antenaActiva, bandaActiva)) {
        flagsSistema |= FLAG_BANDA_NO_COMPATIBLE;
        detenerMotores();
    } else {
        flagsSistema &= ~FLAG_BANDA_NO_COMPATIBLE;
    }
    guardarAntenasNVS();
}

// ============================================================================
// NVS: RELÉS
// ============================================================================
void inicializarReleMapPorDefecto() {
    for (uint8_t i = 0; i < MAX_ANTENAS; i++) {
        releMapAntena[i] = (i < 8) ? (1 << i) : 0;
    }
    releEstadoActual = 0;
}

void cargarReleMapNVS() {
    prefs.begin("esclavo9300", true);
    size_t leido = prefs.getBytes("releMap", releMapAntena, sizeof(releMapAntena));
    releEstadoActual = prefs.getUChar("rele_estado", 0);
    prefs.end();
    if (leido != sizeof(releMapAntena)) {
        inicializarReleMapPorDefecto();
        guardarReleMapNVS();
    }
}

void guardarReleMapNVS() {
    prefs.begin("esclavo9300", false);
    prefs.putBytes("releMap", releMapAntena, sizeof(releMapAntena));
    prefs.putUChar("rele_estado", releEstadoActual);
    prefs.end();
}

void aplicarReleDeAntena(uint8_t idAntena) {
    if (idAntena >= MAX_ANTENAS) return;
    releEstadoActual = releMapAntena[idAntena];
    tca9555EscribirRele(releEstadoActual);
}

// ============================================================================
// NVS: MOTORES
// ============================================================================
void inicializarMotorCfgPorDefecto() {
    for (int i = 0; i < 4; i++) {
        motorCfg[i].ratio               = (i < 2) ? RATIO_C1_DEFECTO : RATIO_M3_DEFECTO;
        motorCfg[i].micropasos          = MICROPASOS_TB6600;
        motorCfg[i].pasosPorVueltaMotor = PASOS_POR_VUELTA_MOTOR;
        motorCfg[i].backlash            = (i == 0) ? BACKLASH_C1_DEFECTO :
                                          (i == 1) ? BACKLASH_C2_DEFECTO :
                                          (i == 2) ? BACKLASH_M3_DEFECTO :
                                                     BACKLASH_M4_DEFECTO;
        motorCfg[i].velocidadMin        = (i < 2) ? VELOCIDAD_C1_C2_MIN_DEFECTO
                                                  : VELOCIDAD_M3_M4_MIN_DEFECTO;
        motorCfg[i].velocidadMax        = (i < 2) ? VELOCIDAD_C1_C2_MAX_DEFECTO
                                                  : VELOCIDAD_M3_M4_MAX_DEFECTO;
        motorCfg[i].corrienteTB6600     = CORRIENTE_TB6600_DEFECTO;
        motorCfg[i].invertirDireccion   = 0;
        motorCfg[i].habilitado          = 1;
    }
}

void cargarMotorCfgNVS() {
    prefs.begin("esclavo9300", true);
    size_t leido = prefs.getBytes("motorCfg", motorCfg, sizeof(motorCfg));
    prefs.end();
    if (leido != sizeof(motorCfg)) {
        inicializarMotorCfgPorDefecto();
        guardarMotorCfgNVS();
    }
}

void guardarMotorCfgNVS() {
    prefs.begin("esclavo9300", false);
    prefs.putBytes("motorCfg", motorCfg, sizeof(motorCfg));
    prefs.end();
}

// ============================================================================
// NVS: CONFIGURACIÓN GENERAL Y VIENTO
// ============================================================================
void hexStringToBytes(const String& hex, uint8_t* out, size_t len) {
    for (size_t i = 0; i < len; i++) {
        char buf[3] = { hex[i*2], hex[i*2+1], '\0' };
        out[i] = (uint8_t)strtoul(buf, NULL, 16);
    }
}

void cargarConfiguracionNVS() {
    prefs.begin("esclavo9300", true);
    String ipM = prefs.getString("master_ip", "");
    if (ipM.length() > 0) ipMaestro.fromString(ipM);
    puertoActivo = prefs.getInt("port", PUERTO_UDP_DEFECTO);
    String aesHex = prefs.getString("aes", "");
    if (aesHex.length() == 64) hexStringToBytes(aesHex, claveAES, 32);
    else memcpy_P(claveAES, CLAVE_AES_DEFECTO, 32);
    hashClaveCRC32  = calcularCRC32(claveAES, 32);
    factorVoltajeK  = prefs.getFloat("factor_k", FACTOR_VOLTAJE_K_DEFECTO);
    perfilCalActivo = prefs.getUChar("perfil", 0);
    prefs.end();
}

void guardarConfiguracionNVS() {
    prefs.begin("esclavo9300", false);
    prefs.putString("master_ip", ipMaestro.toString());
    prefs.putInt("port", puertoActivo);
    prefs.putFloat("factor_k", factorVoltajeK);
    prefs.putUChar("perfil", perfilCalActivo);
    prefs.end();
}

void cargarWindConfigNVS() {
    prefs.begin("esclavo9300", true);
    windLimiteParkingKmh    = prefs.getFloat("wind_park", WIND_DEFAULT_PARKING_KMH);
    windLimiteDesparkingKmh = prefs.getFloat("wind_desc", WIND_DEFAULT_DESPARKING_KMH);
    windToleranciaDeg       = prefs.getFloat("wind_tol",  WIND_DEFAULT_TOLERANCIA_DEG);
    prefs.end();
    if (windLimiteParkingKmh < WIND_MIN_PARKING_KMH ||
        windLimiteParkingKmh > WIND_MAX_PARKING_KMH) {
        windLimiteParkingKmh = WIND_DEFAULT_PARKING_KMH;
    }
    if (windLimiteDesparkingKmh < WIND_MIN_DESPARKING_KMH ||
        windLimiteDesparkingKmh >= windLimiteParkingKmh - 5.0f) {
        windLimiteDesparkingKmh = WIND_DEFAULT_DESPARKING_KMH;
    }
    if (windToleranciaDeg < WIND_MIN_TOLERANCIA_DEG ||
        windToleranciaDeg > WIND_MAX_TOLERANCIA_DEG) {
        windToleranciaDeg = WIND_DEFAULT_TOLERANCIA_DEG;
    }
}

void guardarWindConfigNVS() {
    prefs.begin("esclavo9300", false);
    prefs.putFloat("wind_park", windLimiteParkingKmh);
    prefs.putFloat("wind_desc", windLimiteDesparkingKmh);
    prefs.putFloat("wind_tol",  windToleranciaDeg);
    prefs.end();
}

// ============================================================================
// MODO DEGRADADO Y DETECCIÓN DE FALLOS
// ============================================================================
void detectarFallos() {
    if (brujulas.bnoAzOk) flagsSistema &= ~FLAG_BNO_AZ_ERROR;
    else                  flagsSistema |=  FLAG_BNO_AZ_ERROR;
    if (brujulas.bnoElOk) flagsSistema &= ~FLAG_BNO_EL_ERROR;
    else                  flagsSistema |=  FLAG_BNO_EL_ERROR;

    if (gps.hayFix()) flagsSistema &= ~FLAG_GPS_ERROR;
    else              flagsSistema |=  FLAG_GPS_ERROR;

    if (inaValido) flagsSistema &= ~FLAG_INA228_ERROR;
    if (!adsRfOk)   flagsSistema |= FLAG_ADS_RF_ERROR;
    if (!climaOk)   flagsSistema |= FLAG_CLIMA_ERROR;
    if (!tca9555Ok) flagsSistema |= FLAG_TCA9555_DEG;

    int64_t posM3 = encoders.leerPos(&encoders.posEjeM3);
    int64_t posM4 = encoders.leerPos(&encoders.posEjeM4);
    uint32_t cM3 = encoders.cuentasPorVueltaEje(EncoderManager::indiceEncoderEje(3));
    uint32_t cM4 = encoders.cuentasPorVueltaEje(EncoderManager::indiceEncoderEje(4));
    brujulas.aplicarFallbackEncoders(posM3, posM4, cM3, cM4, flagsSistema);

    static unsigned long tSobre = 0;
    static unsigned long tUltimoDisparo = 0;
    if (!inaValido) {
        tSobre = 0;
    } else if (inaCorriente > UMBRAL_SOBRECORRIENTE_A) {
        if (tSobre == 0) tSobre = millis();
        if (millis() - tSobre >= TIEMPO_SOBRECORRIENTE_MS) {
            if (!(flagsSistema & FLAG_SOBRECORRIENTE))
                Serial.printf("SOBRECORRIENTE %.2f A: parada de emergencia\n", inaCorriente);
            flagsSistema |= FLAG_SOBRECORRIENTE;
            tUltimoDisparo = millis();
            if (estadoMotorActual != MOTOR_IDLE) detenerMotores();
        }
    } else if (inaCorriente < UMBRAL_SOBRECORRIENTE_A * 0.85f) {
        tSobre = 0;
        bool avisoCaducado = (tUltimoDisparo == 0) ||
                             (millis() - tUltimoDisparo >= TIEMPO_MIN_AVISO_SOBRECORRIENTE_MS);
        if (avisoCaducado) {
            flagsSistema &= ~FLAG_SOBRECORRIENTE;
            tUltimoDisparo = 0;
        }
    }

    static unsigned long tTemp = 0;
    float tControl = inaValido ? inaTemp : (climaOk ? tempAmb : -999.0f);
    if (tControl > UMBRAL_TEMP_ALTA_C) {
        if (tTemp == 0) tTemp = millis();
        if (millis() - tTemp >= TIEMPO_TEMP_ALTA_MS) {
            if (!(flagsSistema & FLAG_TEMP_ALTA))
                Serial.printf("TEMPERATURA ALTA: %.1f C\n", tControl);
            flagsSistema |= FLAG_TEMP_ALTA;
        }
    } else if (tControl < UMBRAL_TEMP_ALTA_C - 5.0f) {
        tTemp = 0;
        flagsSistema &= ~FLAG_TEMP_ALTA;
    }

    for (int i = 0; i < 4; i++) {
        if (!motorCfg[i].habilitado) flagsSistema |= (FLAG_MOTOR_C1_DEG << i);
        else                         flagsSistema &= ~(FLAG_MOTOR_C1_DEG << i);
    }

    encoders.actualizarFlags(flagsSistema);
    finalesCarrera.aplicarFlags(flagsSistema);
    wdt.actualizarFlag(flagsSistema);
    parking.actualizarFlags(flagsSistema);
}

void actualizarModoDegradado() {
    bool deg = false;
    if (flagsSistema & FLAG_INA228_ERROR) deg = true;
    if (flagsSistema & FLAG_ADS_RF_ERROR) deg = true;
    if (flagsSistema & FLAG_BNO_AZ_ERROR) deg = true;
    if (flagsSistema & FLAG_BNO_EL_ERROR) deg = true;
    if (flagsSistema & FLAG_TCA9555_DEG)  deg = true;
    if (flagsSistema & FLAG_MOTOR_C1_DEG) deg = true;
    if (flagsSistema & FLAG_MOTOR_C2_DEG) deg = true;
    if (flagsSistema & FLAG_MOTOR_M3_DEG) deg = true;
    if (flagsSistema & FLAG_MOTOR_M4_DEG) deg = true;

    if (deg) flagsSistema |= FLAG_MODO_DEGRADADO;
    else     flagsSistema &= ~FLAG_MODO_DEGRADADO;
}

bool motorDisponible(uint8_t motorId) {
    if (motorId < 1 || motorId > 4) return false;
    if (!motorCfg[motorId - 1].habilitado) return false;
    if (!motorHabilitado[motorId - 1]) return false;
    return true;
}

bool encoderDisponible(uint8_t idEncoder) {
    return encoders.disponible(idEncoder);
}

// ============================================================================
// CONVERSIÓN GRADOS ↔ POSICIÓN DEL ENCODER
// ============================================================================
static int64_t gradosAPosicion(float grados, uint8_t motorId) {
    uint8_t  idxEnc  = EncoderManager::indiceEncoderEje(motorId);
    uint32_t cuentas = encoders.cuentasPorVueltaEje(idxEnc);
    bool     encOk   = encoders.disponible(idxEnc);
    if (encOk && cuentas > 0) {
        return (int64_t)((grados / 360.0f) * (float)cuentas);
    }
    int64_t pulsosV = pulsosPorVueltaSalida(motorId - 1);
    if (pulsosV <= 0) pulsosV = PULSOS_POR_VUELTA_M3_M4;
    return (int64_t)((grados / 360.0f) * (float)pulsosV);
}

// ============================================================================
// PROCESAMIENTO DE COMANDOS DEL MAESTRO
// ============================================================================
void procesarComando(const PayloadComando& cmd) {
    // --- Bloqueo por parking ---
    bool cmdMovimiento = (cmd.codigoComando == CMD_MOVER_M3     ||
                          cmd.codigoComando == CMD_MOVER_M4     ||
                          cmd.codigoComando == CMD_MOVER_SATELITE ||
                          cmd.codigoComando == CMD_MOVER_C1     ||
                          cmd.codigoComando == CMD_MOVER_MANUAL ||
                          cmd.codigoComando == CMD_AUTOTUNE     ||
                          cmd.codigoComando == CMD_HOMING);
    if (cmdMovimiento && parking.enParking()) {
        Serial.printf("CMD 0x%02X bloqueado: parking activo (motivo=%u)\n",
                      cmd.codigoComando, (unsigned)parking.motivo());
        enviarTramaConfigAck(cmd.codigoComando, 1, 0x0001);  // error parking
        return;
    }

    switch (cmd.codigoComando) {
        case CMD_RESYNC:
            ultimoNonceAceptado = 1;
            wdt.resetEnlace();
            break;

        case CMD_HEARTBEAT:
            wdt.resetEnlace();
            break;

        case CMD_MOVER_M3:
            if (antenaPuedeRotar(antenaActiva))
                moverMotorHacia(3, gradosAPosicion(cmd.anguloAzimut, 3));
            break;

        case CMD_MOVER_M4:
            if (antenaPuedeElevar(antenaActiva))
                moverMotorHacia(4, gradosAPosicion(cmd.anguloElevacion, 4));
            break;

        case CMD_MOVER_SATELITE:
            if (antenaPuedeRotar(antenaActiva))
                moverMotorHacia(3, gradosAPosicion(cmd.anguloAzimut, 3));
            if (antenaPuedeElevar(antenaActiva))
                moverMotorHacia(4, gradosAPosicion(cmd.anguloElevacion, 4));
            break;

        case CMD_MOVER_C1:
            if (antenaPuedeSintonizar(antenaActiva)) {
                if (cmd.frecuencia >= CAT_FREQ_MIN_HZ && cmd.frecuencia <= CAT_FREQ_MAX_HZ)
                    frecuenciaActual = cmd.frecuencia;
                int64_t pulsosC1 = interpolarSplineCubico(
                    identificarBanda(cmd.frecuencia), cmd.frecuencia, true);
                moverMotorHacia(1, pulsosC1);
            }
            break;

        case CMD_MOVER_MANUAL:
            if (cmd.valor1 != 0 && antenaPuedeSintonizar(antenaActiva))
                moverMotorHacia(1, encoders.leerPos(&encoders.posEjeC1) + cmd.valor1);
            if (cmd.valor2 != 0 && antenaPuedeAcoplar(antenaActiva))
                moverMotorHacia(2, encoders.leerPos(&encoders.posEjeC2) + cmd.valor2);
            break;

        case CMD_STOP_ALL:
            detenerMotores();
            break;

        case CMD_SAVE:
            ejecutarGuardar();
            enviarTramaConfigAck(CMD_SAVE, 0, 0);
            break;

        case CMD_HOMING:
            if (cmd.paramByte < HOMING_EJE_C1 ||
                cmd.paramByte > HOMING_EJE_M4_ELEVACION) {
                Serial.printf("CMD_HOMING ignorado: eje inválido (%u)\n",
                              (unsigned)cmd.paramByte);
            } else {
                ejecutarHoming(cmd.paramByte);
            }
            break;

        case CMD_CALIBRAR_BRUJULA:
            ejecutarCalibracionBrujula();
            break;

        case CMD_AUTOTUNE:
            ejecutarAutotune();
            break;

        case CMD_SET_POTENCIA:
            // La potencia del rig la gestiona el Maestro por CAT.
            break;

        case CMD_SET_FRECUENCIA:
            if (cmd.frecuencia >= CAT_FREQ_MIN_HZ && cmd.frecuencia <= CAT_FREQ_MAX_HZ) {
                frecuenciaActual = cmd.frecuencia;
                int8_t idxB = bandaPorFrecuencia(cmd.frecuencia);
                if (idxB >= 0) {
                    bandaActiva = (uint8_t)idxB;
                    if (!bandaActivaEnAntena(antenaActiva, bandaActiva)) {
                        flagsSistema |= FLAG_BANDA_NO_COMPATIBLE;
                        detenerMotores();
                    } else {
                        flagsSistema &= ~FLAG_BANDA_NO_COMPATIBLE;
                    }
                }
            }
            break;

        case CMD_RELE_RF:
            tca9555EscribirRele(cmd.paramByte);
            releEstadoActual = cmd.paramByte;
            break;

        // --- v1.0.17: viento y parking ---
        case CMD_SET_WIND_LIMIT: {
            float limP = (float)cmd.valor1;
            float limD = (float)cmd.valor2;
            bool ok = (limP >= WIND_MIN_PARKING_KMH && limP <= WIND_MAX_PARKING_KMH &&
                       limD >= WIND_MIN_DESPARKING_KMH && limD < limP - 5.0f);
            if (ok) {
                windLimiteParkingKmh    = limP;
                windLimiteDesparkingKmh = limD;
                parking.setUmbrales(windLimiteParkingKmh,
                                    windLimiteDesparkingKmh,
                                    windToleranciaDeg);
                guardarWindConfigNVS();
                Serial.printf("VIENTO: límites actualizados a %.0f / %.0f km/h\n",
                              (double)windLimiteParkingKmh,
                              (double)windLimiteDesparkingKmh);
                enviarTramaConfigAck(CMD_SET_WIND_LIMIT, 0, 0);
            } else {
                Serial.printf("VIENTO: límites rechazados (P=%.0f D=%.0f)\n",
                              (double)limP, (double)limD);
                enviarTramaConfigAck(CMD_SET_WIND_LIMIT, 1, 1);
            }
            break;
        }

        case CMD_FORZAR_PARKING: {
            bool ok = parking.toggleParkingForzado();
            parking.actualizarFlags(flagsSistema);
            if (ok) {
                Serial.printf("PARKING forzado: nuevo estado=%u motivo=%u\n",
                              (unsigned)parking.estado(),
                              (unsigned)parking.motivo());
                enviarTramaConfigAck(CMD_FORZAR_PARKING, 0,
                                     (uint16_t)parking.estado());
            } else {
                enviarTramaConfigAck(CMD_FORZAR_PARKING, 1, (uint16_t)parking.estado());
            }
            break;
        }

        case CMD_DESPARKING: {
            bool ok = parking.desforzarParking();
            parking.actualizarFlags(flagsSistema);
            if (ok) {
                Serial.println("PARKING: desforzado por el operador");
                enviarTramaConfigAck(CMD_DESPARKING, 0, 0);
            } else {
                enviarTramaConfigAck(CMD_DESPARKING, 1, (uint16_t)parking.estado());
            }
            break;
        }

        case CMD_GET_WIND_STATUS:
            enviarTramaWindStatus();
            break;

        case CMD_SET_HEAT: {
            bool on = cmd.paramByte != 0;
            bool ok = viento.setCalefactor(on);
            if (ok) {
                if (on) flagsSistema |= FLAG_HEAT_ON;
                else    flagsSistema &= ~FLAG_HEAT_ON;
                enviarTramaConfigAck(CMD_SET_HEAT, 0, on ? 1 : 0);
            } else {
                enviarTramaConfigAck(CMD_SET_HEAT, 1, 0);
            }
            break;
        }

        case CMD_SET_WIND_TOLERANCIA: {
            float tol = (float)cmd.valor1;
            if (tol >= WIND_MIN_TOLERANCIA_DEG && tol <= WIND_MAX_TOLERANCIA_DEG) {
                windToleranciaDeg = tol;
                parking.setUmbrales(windLimiteParkingKmh,
                                    windLimiteDesparkingKmh,
                                    windToleranciaDeg);
                guardarWindConfigNVS();
                Serial.printf("VIENTO: tolerancia de seguimiento %.1f°\n", (double)tol);
                enviarTramaConfigAck(CMD_SET_WIND_TOLERANCIA, 0, 0);
            } else {
                enviarTramaConfigAck(CMD_SET_WIND_TOLERANCIA, 1, 1);
            }
            break;
        }

        // --- Antenas, bandas, relés ---
        case CMD_SET_ANTENA:
            if (cmd.paramByte < MAX_ANTENAS) {
                aplicarAntenaActiva(cmd.paramByte);
                if (!bandaActivaEnAntena(antenaActiva, bandaActiva)) {
                    flagsSistema |= FLAG_BANDA_NO_COMPATIBLE;
                    detenerMotores();
                } else {
                    flagsSistema &= ~FLAG_BANDA_NO_COMPATIBLE;
                }
            }
            break;

        case CMD_SET_BANDA:
            if (cmd.paramByte < NUM_BANDAS_TOTALES) {
                aplicarBandaActiva(cmd.paramByte);
                if (!bandaActivaEnAntena(antenaActiva, bandaActiva)) {
                    flagsSistema |= FLAG_BANDA_NO_COMPATIBLE;
                    detenerMotores();
                } else {
                    flagsSistema &= ~FLAG_BANDA_NO_COMPATIBLE;
                }
            }
            break;

        case CMD_SET_BANDA_ANTENA:
            if (cmd.valor1 >= 0 && cmd.valor1 < MAX_ANTENAS &&
                cmd.valor2 >= 0 && cmd.valor2 < NUM_BANDAS_TOTALES) {
                setBandaEnAntena((uint8_t)cmd.valor1, (uint8_t)cmd.valor2,
                                 cmd.paramByte != 0);
                guardarAntenasNVS();
            }
            break;

        case CMD_SET_NOMBRE_ANTENA:  procesarNombreAntena(cmd);  break;
        case CMD_SET_MOTORES_ANTENA:
            if (cmd.valor1 >= 0 && cmd.valor1 < MAX_ANTENAS) {
                setMotoresAntena((uint8_t)cmd.valor1, (uint8_t)cmd.valor2);
                guardarAntenasNVS();
            }
            break;

        case CMD_GET_CONFIG_ANTENAS:
            enviarTramaReleMap();
            enviarConfigMotores();
            enviarConfigEncoders();
            break;

        case CMD_SET_CONFIG_RED:           procesarConfigRed(cmd);           break;
        case CMD_SET_CLAVE_AES:            procesarClaveAES(cmd);            break;
        case CMD_SET_CALIBRACION_PUNTO:    procesarCalibracionPunto(cmd);    break;
        case CMD_GET_CALIBRACION:
            for (int b = 0; b < NUM_BANDAS_HF; b++)
                for (int p = 0; p < PUNTOS_POR_BANDA; p++)
                    enviarTramaCalibracion(b, p);
            break;
        case CMD_SET_RELE_MAP:             procesarReleMap(cmd);             break;
        case CMD_SET_RELE_ESTADO:
            tca9555EscribirRele(cmd.paramByte);
            releEstadoActual = cmd.paramByte;
            guardarReleMapNVS();
            break;
        case CMD_GET_RELE_MAP:             enviarTramaReleMap();             break;

        case CMD_SET_MOTOR_CONFIG:         procesarConfigMotor(cmd);         break;
        case CMD_SET_ENCODER_CONFIG:       procesarConfigEncoder(cmd);       break;
        case CMD_GET_MOTOR_CONFIG:         enviarConfigMotores();            break;
        case CMD_GET_ENCODER_CONFIG:       enviarConfigEncoders();           break;

        default:
            Serial.printf("Comando desconocido: 0x%02X\n", cmd.codigoComando);
            break;
    }
}

// ============================================================================
// CONFIGURACIÓN DESDE EL MAESTRO (motor, encoder, antena, red, AES...)
// ============================================================================
void procesarConfigMotor(const PayloadComando& cmd) {
    uint8_t idMotor  = (uint8_t)cmd.valor1;
    uint8_t idxParam = cmd.paramByte;
    if (idMotor < 1 || idMotor > 4) {
        enviarTramaConfigAck(CMD_SET_MOTOR_CONFIG, 1, 1);
        return;
    }
    switch (idxParam) {
        case 0: motorCfg[idMotor-1].ratio               = (uint16_t)cmd.valor2; break;
        case 1: motorCfg[idMotor-1].micropasos          = (uint8_t)cmd.valor2;  break;
        case 2: motorCfg[idMotor-1].pasosPorVueltaMotor = (uint16_t)cmd.valor2; break;
        case 3: motorCfg[idMotor-1].backlash            = cmd.valor2;           break;
        case 4: motorCfg[idMotor-1].velocidadMin        = (uint16_t)cmd.valor2; break;
        case 5: motorCfg[idMotor-1].velocidadMax        = (uint16_t)cmd.valor2; break;
        case 6: motorCfg[idMotor-1].corrienteTB6600     = cmd.anguloAzimut;     break;
        case 7: motorCfg[idMotor-1].invertirDireccion   = (uint8_t)cmd.valor2;  break;
        case 8: motorCfg[idMotor-1].habilitado          = (uint8_t)cmd.valor2;  break;
        default: enviarTramaConfigAck(CMD_SET_MOTOR_CONFIG, 1, 2); return;
    }
    guardarMotorCfgNVS();
    enviarTramaConfigAck(CMD_SET_MOTOR_CONFIG, 0, 0);
    enviarConfigMotores();
}

void procesarConfigEncoder(const PayloadComando& cmd) {
    uint8_t idEnc    = (uint8_t)cmd.valor1;
    uint8_t idxParam = cmd.paramByte;
    if (idEnc >= 8) {
        enviarTramaConfigAck(CMD_SET_ENCODER_CONFIG, 1, 1);
        return;
    }
    switch (idxParam) {
        case 0: encoders.cfg[idEnc].ppr        = (uint16_t)cmd.valor2; break;
        case 1: encoders.cfg[idEnc].ratioDisco = cmd.anguloAzimut;     break;
        case 2: encoders.cfg[idEnc].invertir   = (uint8_t)cmd.valor2;  break;
        case 3: encoders.cfg[idEnc].filtro     = (uint8_t)cmd.valor2;  break;
        case 4: encoders.cfg[idEnc].habilitado = (uint8_t)cmd.valor2;  break;
        default: enviarTramaConfigAck(CMD_SET_ENCODER_CONFIG, 1, 2); return;
    }
    encoders.actualizarFlags(flagsSistema);
    prefs.begin("esclavo9300", false);
    prefs.putBytes("encoderCfg", encoders.cfg, sizeof(encoders.cfg));
    prefs.end();
    enviarTramaConfigAck(CMD_SET_ENCODER_CONFIG, 0, 0);
    enviarConfigEncoders();
}

static char    bufferNombreAntena[MAX_ANTENAS][MAX_NOMBRE_ANTENA];
static uint8_t offsetNombreAntena[MAX_ANTENAS] = {0};

void procesarNombreAntena(const PayloadComando& cmd) {
    uint8_t idAntena = (uint8_t)cmd.valor1;
    uint8_t offset   = cmd.paramByte;
    if (idAntena >= MAX_ANTENAS) return;
    if (offset > 24 || (offset % 8) != 0) return;

    uint64_t chars = (uint64_t)cmd.valor2;
    for (int i = 0; i < 8; i++) {
        bufferNombreAntena[idAntena][offset + i] = (char)((chars >> (i * 8)) & 0xFF);
    }
    if (offset == 24) {
        bufferNombreAntena[idAntena][MAX_NOMBRE_ANTENA - 1] = '\0';
        setNombreAntena(idAntena, bufferNombreAntena[idAntena]);
        guardarAntenasNVS();
        offsetNombreAntena[idAntena] = 0;
        enviarTramaConfigAck(CMD_SET_NOMBRE_ANTENA, 0, idAntena);
    } else {
        offsetNombreAntena[idAntena] = offset + 8;
    }
}

static char bufferSSID[33] = {0};
static char bufferPASS[65] = {0};

void procesarConfigRed(const PayloadComando& cmd) {
    uint8_t campo  = (uint8_t)cmd.valor1;
    uint8_t offset = cmd.paramByte;
    if ((offset % 8) != 0 || offset > 56) {
        enviarTramaConfigAck(CMD_SET_CONFIG_RED, 1, offset);
        return;
    }
    uint64_t chars = (uint64_t)cmd.valor2;
    char trozo[8];
    for (int i = 0; i < 8; i++) trozo[i] = (char)((chars >> (i * 8)) & 0xFF);

    bool grabar = false;
    if (campo == CFG_RED_SSID) {
        if (offset > 24) { enviarTramaConfigAck(CMD_SET_CONFIG_RED, 1, offset); return; }
        if (offset == 0) memset(bufferSSID, 0, sizeof(bufferSSID));
        memcpy(bufferSSID + offset, trozo, 8);
        if (offset == 24) grabar = true;
    } else if (campo == CFG_RED_PASS) {
        if (offset == 0) memset(bufferPASS, 0, sizeof(bufferPASS));
        memcpy(bufferPASS + offset, trozo, 8);
        if (offset == 56) grabar = true;
    } else if (campo == CFG_RED_MASTER_IP || campo == CFG_RED_PORT) {
        char valor[9];
        memcpy(valor, trozo, 8);
        valor[8] = '\0';
        prefs.begin("esclavo9300", false);
        if (campo == CFG_RED_MASTER_IP) prefs.putString("master_ip", valor);
        else                            prefs.putInt("port", atoi(valor));
        prefs.end();
    } else {
        enviarTramaConfigAck(CMD_SET_CONFIG_RED, 1, campo);
        return;
    }
    if (grabar) {
        prefs.begin("esclavo9300", false);
        if (campo == CFG_RED_SSID) {
            bufferSSID[32] = '\0';
            prefs.putString("ssid", bufferSSID);
            Serial.printf("SSID configurado: \"%s\"\n", bufferSSID);
        } else {
            bufferPASS[64] = '\0';
            prefs.putString("pass", bufferPASS);
            Serial.printf("PASS configurada (%u caracteres)\n",
                          (unsigned)strlen(bufferPASS));
        }
        prefs.end();
    }
    enviarTramaConfigAck(CMD_SET_CONFIG_RED, 0, (uint16_t)((campo << 8) | offset));
}

void procesarClaveAES(const PayloadComando& cmd) {
    uint8_t offset = cmd.paramByte;
    if (offset > 24) { enviarTramaConfigAck(CMD_SET_CLAVE_AES, 1, 1); return; }
    uint64_t chars = (uint64_t)cmd.valor2;
    for (int i = 0; i < 8; i++) claveAES[offset + i] = (uint8_t)((chars >> (i * 8)) & 0xFF);
    if (offset == 24) {
        hashClaveCRC32 = calcularCRC32(claveAES, 32);
        prefs.begin("esclavo9300", false);
        String aesHex = "";
        for (int i = 0; i < 32; i++) {
            char b[3]; snprintf(b, sizeof(b), "%02x", claveAES[i]);
            aesHex += b;
        }
        prefs.putString("aes", aesHex);
        prefs.end();
        enviarTramaConfigAck(CMD_SET_CLAVE_AES, 0, 0);
    } else {
        enviarTramaConfigAck(CMD_SET_CLAVE_AES, 0, offset + 8);
    }
}

void procesarCalibracionPunto(const PayloadComando& cmd) {
    uint8_t banda = (uint8_t)((cmd.valor1 >> 8) & 0xFF);
    uint8_t punto = (uint8_t)(cmd.valor1 & 0xFF);
    if (banda >= NUM_BANDAS_HF || punto >= PUNTOS_POR_BANDA) {
        enviarTramaConfigAck(CMD_SET_CALIBRACION_PUNTO, 1, 1);
        return;
    }
    xSemaphoreTake(mutexCal, portMAX_DELAY);
    matrizCal[banda][punto].pulsoC1 = cmd.valor2;
    matrizCal[banda][punto].pulsoC2 = (int64_t)(cmd.anguloAzimut);
    xSemaphoreGive(mutexCal);
    guardarPerfilLittleFS(perfilCalActivo);
    enviarTramaConfigAck(CMD_SET_CALIBRACION_PUNTO, 0, (banda << 8) | punto);
    enviarTramaCalibracion(banda, punto);
}

void procesarReleMap(const PayloadComando& cmd) {
    uint8_t idAntena = (uint8_t)cmd.valor1;
    if (idAntena >= MAX_ANTENAS) {
        enviarTramaConfigAck(CMD_SET_RELE_MAP, 1, 1);
        return;
    }
    releMapAntena[idAntena] = cmd.paramByte;
    guardarReleMapNVS();
    if (idAntena == antenaActiva) {
        releEstadoActual = releMapAntena[idAntena];
        tca9555EscribirRele(releEstadoActual);
    }
    enviarTramaConfigAck(CMD_SET_RELE_MAP, 0, idAntena);
    enviarTramaReleMap();
}
// ============================================================================
// TAREA DE COMUNICACIÓN UDP
// ============================================================================
void tareaComunicacionUDP(void* pvParameters) {
    esp_task_wdt_add(NULL);
    uint8_t bufIn[TAMANO_PAQUETE_UDP_MAX];
    uint8_t decOut[TAMANO_PAQUETE_UDP_MAX];
    unsigned long ultimoEnvioTelemetria = 0;

    vTaskDelay(pdMS_TO_TICKS(1000));

    for (;;) {
        esp_task_wdt_reset();
        int len = udp.parsePacket();
        if (len > (int)(TAMANO_IV_GCM + TAMANO_TAG_GCM) &&
            len <= (int)TAMANO_PAQUETE_UDP_MAX) {
            IPAddress remota = udp.remoteIP();
            size_t payloadLen = len - TAMANO_IV_GCM - TAMANO_TAG_GCM;
            if (ipMaestro == IPAddress(0, 0, 0, 0)) {
                ipMaestro = remota;
                puertoMaestro = udp.remotePort();
                Serial.printf("Maestro detectado: %s:%u\n",
                              ipMaestro.toString().c_str(), puertoMaestro);
            }
            if (remota != ipMaestro) {
                udp.clear();
                vTaskDelay(pdMS_TO_TICKS(5));
                continue;
            }
            udp.read(bufIn, len);
            if (descifrarPaqueteGCM(bufIn, payloadLen, decOut)) {
                if (payloadLen == sizeof(PayloadComando)) {
                    PayloadComando cmd;
                    memcpy(&cmd, decOut, sizeof(cmd));
                    if (cmd.hashClave != hashClaveCRC32) {
                        flagsSistema |= FLAG_AES_ERROR;
                        vTaskDelay(pdMS_TO_TICKS(5));
                        continue;
                    }
                    if (cmd.codigoComando != CMD_RESYNC &&
                        cmd.nonce <= ultimoNonceAceptado) {
                        flagsSistema |= FLAG_NONCE_ERROR;
                        vTaskDelay(pdMS_TO_TICKS(5));
                        continue;
                    }
                    ultimoNonceAceptado = cmd.nonce;
                    wdt.resetEnlace();

                    // RESYNC/HEARTBEAT/STOP se atienden de inmediato.
                    if (cmd.codigoComando == CMD_HEARTBEAT) {
                        // nada
                    } else if (cmd.codigoComando == CMD_RESYNC) {
                        ultimoNonceAceptado = 1;
                        xQueueReset(colaComandos);
                    } else if (cmd.codigoComando == CMD_STOP_ALL) {
                        xQueueReset(colaComandos);
                        detenerMotores();
                    } else if (xQueueSend(colaComandos, &cmd, 0) != pdTRUE) {
                        Serial.printf("Cola llena: CMD 0x%02X descartado\n",
                                      cmd.codigoComando);
                    }
                }
            } else {
                flagsSistema |= FLAG_AES_ERROR;
            }
        }

        wdt.actualizarFlag(flagsSistema);

        if (millis() - ultimoEnvioTelemetria >= PERIODO_ENVIO_TELEMETRIA_MS) {
            enviarTramaA();
            enviarTramaB();
            ultimoEnvioTelemetria = millis();
        }
        vTaskDelay(pdMS_TO_TICKS(PERIODO_TAREA_UDP_MS));
    }
}

// ============================================================================
// TAREA DE COMANDOS
// ============================================================================
void tareaComandos(void* pvParameters) {
    esp_task_wdt_add(NULL);
    PayloadComando cmd;
    for (;;) {
        esp_task_wdt_reset();
        if (xQueueReceive(colaComandos, &cmd, pdMS_TO_TICKS(100)) == pdTRUE) {
            abortarMovimiento = false;
            procesarComando(cmd);
            esp_task_wdt_reset();
        }
    }
}

// ============================================================================
// TAREA DE MOTORES (solo volcado de PCNT)
// ============================================================================
void tareaMotores(void* pvParameters) {
    esp_task_wdt_add(NULL);
    for (;;) {
        esp_task_wdt_reset();
        encoders.volcarPCNT();
        if (wdt.enlaceCaido() && estadoMotorActual != MOTOR_IDLE) {
            detenerMotores();
        }
        vTaskDelay(pdMS_TO_TICKS(PERIODO_TAREA_MOTORES_MS));
    }
}

// ============================================================================
// TAREA DE SENSORES (INA/ADS/clima + BNO + modo degradado)
// ============================================================================
void tareaSensores(void* pvParameters) {
    esp_task_wdt_add(NULL);
    for (;;) {
        esp_task_wdt_reset();
        leerSensoresI2C();
        brujulas.leer();
        detectarFallos();
        actualizarModoDegradado();
        vTaskDelay(pdMS_TO_TICKS(PERIODO_TAREA_SENSORES_MS));
    }
}

// ============================================================================
// TAREA DE GPS
// ============================================================================
void tareaGPS(void* pvParameters) {
    esp_task_wdt_add(NULL);
    for (;;) {
        esp_task_wdt_reset();
        gps.leer(flagsSistema);
        vTaskDelay(pdMS_TO_TICKS(PERIODO_TAREA_GPS_MS));
    }
}

// ============================================================================
// TAREA DE FINALES DE CARRERA
// ============================================================================
void tareaFinalesCarrera(void* pvParameters) {
    esp_task_wdt_add(NULL);
    for (;;) {
        esp_task_wdt_reset();
        finalesCarrera.leer(flagsSistema);
        if (finalesCarrera.hayFC() && estadoMotorActual != MOTOR_IDLE) {
            Serial.println("FC activo: deteniendo motores");
            detenerMotores();
        }
        vTaskDelay(pdMS_TO_TICKS(PERIODO_TAREA_FC_MS));
    }
}

// ============================================================================
// TAREA DE VIENTO (10 Hz)
// ============================================================================
void tareaViento(void* pvParameters) {
    esp_task_wdt_add(NULL);
    for (;;) {
        esp_task_wdt_reset();
        bool ok = viento.actualizar();

        // Actualizar flags de viento.
        if (!viento.haySensorOk()) {
            flagsSistema |= FLAG_WIND_SENSOR_ERROR;
        } else {
            flagsSistema &= ~FLAG_WIND_SENSOR_ERROR;
        }
        if (viento.velocidadKmh() > parking.umbralParkingKmh()) {
            flagsSistema |= FLAG_WIND_ALTA;
        } else {
            flagsSistema &= ~FLAG_WIND_ALTA;
        }
        if (viento.hayRafaga()) {
            flagsSistema |= FLAG_WIND_RAFAGA;
        } else {
            flagsSistema &= ~FLAG_WIND_RAFAGA;
        }
        if (viento.esCaotico()) {
            flagsSistema |= FLAG_WIND_CAOTICO;
        } else {
            flagsSistema &= ~FLAG_WIND_CAOTICO;
        }
        // Refrescar FLAG_HEAT_ON con el estado real del calefactor
        if (viento.calefactorActivo()) flagsSistema |= FLAG_HEAT_ON;
        else                            flagsSistema &= ~FLAG_HEAT_ON;

        (void)ok;
        vTaskDelay(pdMS_TO_TICKS(PERIODO_TAREA_VIENTO_MS));
    }
}

// ============================================================================
// TAREA DE PARKING (2 Hz)
// ============================================================================
void tareaParking(void* pvParameters) {
    esp_task_wdt_add(NULL);
    for (;;) {
        esp_task_wdt_reset();

        // Pasar la información actual al ParkingManager y obtener las
        // acciones a ejecutar.
        ParkingAccion acc = parking.actualizar(
            viento.velocidadKmh(),
            viento.direccionMediaDeg(),
            viento.esCaotico(),
            wdt.enlaceCaido(),
            wdt.tiempoCaidoMs(),
            brujulas.azimutActual,
            brujulas.elevacionActual);

        // Actualizar flags de parking
        parking.actualizarFlags(flagsSistema);

        // Ejecutar acciones
        if (acc.pararMotores) {
            detenerMotores();
        }
        if (acc.moverAzimut && antenaPuedeRotar(antenaActiva)) {
            moverMotorHacia(3, gradosAPosicion(acc.azimutObjetivo, 3));
        }
        if (acc.moverElevacion && antenaPuedeElevar(antenaActiva)) {
            moverMotorHacia(4, gradosAPosicion(acc.elevacionObjetivo, 4));
        }

        vTaskDelay(pdMS_TO_TICKS(PERIODO_TAREA_PARKING_MS));
    }
}

// ============================================================================
// LOOP PRINCIPAL
// ============================================================================
void loop() {
    static unsigned long tReset = 0;
    if (digitalRead(PIN_RESET_FISICO) == LOW) {
        if (tReset == 0) tReset = millis();
        if (millis() - tReset > TIMEOUT_RESET_FABRICA_MS) {
            Serial.println("RESET DE FÁBRICA: borrando NVS y LittleFS");
            prefs.begin("esclavo9300", false);
            prefs.clear();
            prefs.end();
            LittleFS.format();
            delay(200);
            ESP.restart();
        }
    } else {
        tReset = 0;
    }
    vTaskDelay(pdMS_TO_TICKS(100));
}

// ============================================================================
// FIN DEL ESCLAVO - v1.0.18
// ============================================================================
