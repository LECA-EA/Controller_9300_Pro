// ============================================================================
// CONTROLLER 9300 ARO/SAT - NODO MAESTRO V.1.0.20
// ESP32-S3 N16R8 + FreeRTOS + AES-256-GCM + Portal Cautivo AP Híbrido (LR)
// + Parser Multiprotocolo (EasyComm II, Yaesu, Hy-Gain, Orion) sobre SC16IS752
// + HMI DWIN 4.3" (800x480 horizontal) + CAT multiprotocolo
// + Encoder Manual PCNT + Optoacoplador PTT para rigs sin CAT
// + Gestión de antenas, bandas, relés RF y calibración
// + Modo degradado + Viento y parking (visualización + control)
// Autor: EA2EBK
// Fecha: Diciembre 2026
// ============================================================================
// CAMBIOS v1.0.20
// --------------
//  · Añade homing independiente para C1, C2, M3 (azimut) y M4 (elevación).
//    CMD_HOMING envía el eje en PayloadComando.paramByte.
//  · Se desactiva el antiguo botón global 0x2004; PayloadComando conserva 43 B.
// ============================================================================
// CAMBIOS v1.0.19
// --------------
//  · Añade configuración de indicativo, país, región IARU y locator en la
//    DWIN, con persistencia local en el Maestro.
//  · Añade teclados alfanumérico y numérico con VP de evento compartido.
//  · El locator Maidenhead de 6 caracteres se actualiza desde el GPS cuando
//    se activa el modo automático; no cambia el protocolo Maestro-Esclavo.
// ============================================================================
// CAMBIOS v1.0.18
// --------------
//  · VERSION_FIRMWARE = 1.0.18 (definido en Protocolo9300.h).
//  · PayloadTramaB ha pasado de 20 B a 24 B con dia/mes/anio. El Maestro
//    lee los 3 campos en procesarTramaRecibida() y los pasa a la DWIN
//    como 3 VPs separados (VP_TEXTO_FECHA, VP_TEXTO_HORA_MIN,
//    VP_TEXTO_SEGUNDOS) para evitar el parpadeo del widget completo.
//  · PayloadTramaA incluye el campo perfilActivo (0..4). El Maestro lo
//    lee y lo pasa a la DWIN como VP_ICONO_PERFIL (5 iconos temáticos).
//  · tareaInterfazUsuario() maneja 4 botones táctiles nuevos:
//    VP_BOTON_C1_MAS, VP_BOTON_C1_MENOS, VP_BOTON_C2_MAS, VP_BOTON_C2_MENOS.
//    Cada pulsación envía CMD_MOVER_MANUAL con ±50 pulsos.
//  · tareaInterfazUsuario() maneja el botón APARCAR con 5 estados
//    visuales (VP_BOTON_PARKING_ESTADO) y el aviso de caótico.
//  · Sin cambios en el protocolo UDP (PayloadComando 43 B).
//  · Sin cambios en la lógica de rotor, PTT, autotune, encoder manual,
//    botones físicos ni reset de fábrica (GPIO 45 desde v1.0.17).
// ============================================================================
// CAMBIOS v1.0.17 (heredados)
// ---------------------------
//  · Estructura modular con headers compartidos (Payload.h, SC16IS752.h,
//    CAT_Radio.h, PantallaDWIN.h, Protocolo9300.h).
//  · flags_sistema pasa a uint64_t (64 bits).
//  · 6 comandos nuevos hacia el Esclavo: CMD_SET_WIND_LIMIT,
//    CMD_FORZAR_PARKING, CMD_DESPARKING, CMD_GET_WIND_STATUS,
//    CMD_SET_HEAT, CMD_SET_WIND_TOLERANCIA.
//  · Nuevas variables globales: windLimiteParkingKmh,
//    windLimiteDesparkingKmh, windToleranciaDeg (NVS: wind_park,
//    wind_desc, wind_tol).
//  · Nuevo estado de UI: viento, parking, calefactor.
//  · Nuevos botones físicos: PIN_BTN_PARKING (GPIO 47) y
//    PIN_BTN_GUARDAR_LIMITES (GPIO 48). Reset movido a GPIO 45.
//  · Portal cautivo ampliado: umbrales de viento, calefactor on/off,
//    botón toggle de parking.
//  · API REST ampliada: /api/wind, /api/windlimit, /api/parking, /api/heater.
// ============================================================================

#include <Arduino.h>
#include <ctype.h>
#include <math.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <Wire.h>
#include <Preferences.h>
#include <esp_wifi.h>
#include <esp_random.h>
#include <esp_task_wdt.h>
#include "mbedtls/gcm.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include <driver/pulse_cnt.h>

#include "Protocolo9300.h"
#include "Payload.h"
#include "SC16IS752.h"
#include "CAT_Radio.h"
#include "PantallaDWIN.h"

// ============================================================================
// FALLBACKS DE SEGURIDAD (por si CAT_Radio.h no define las constantes)
// ============================================================================
#ifndef CAT_PROTOCOLO_DEFECTO
#define CAT_PROTOCOLO_DEFECTO        0
#endif
#ifndef CAT_BAUDIOS_DEFECTO
#define CAT_BAUDIOS_DEFECTO          19200
#endif
#ifndef CAT_DIR_CIV_DEFECTO
#define CAT_DIR_CIV_DEFECTO          0x94
#endif
#ifndef CAT_CIV_POTENCIA_MAX
#define CAT_CIV_POTENCIA_MAX         255
#endif
#ifndef CAT_ASCII_POTENCIA_MAX
#define CAT_ASCII_POTENCIA_MAX       100
#endif
#ifndef AUTOTUNE_POTENCIA_BAJA_CIV
#define AUTOTUNE_POTENCIA_BAJA_CIV   50
#endif
#ifndef AUTOTUNE_POTENCIA_BAJA_ASCII
#define AUTOTUNE_POTENCIA_BAJA_ASCII 10
#endif
#ifndef AUTOTUNE_ESPERA_POTENCIA_MS
#define AUTOTUNE_ESPERA_POTENCIA_MS  500
#endif
#ifndef AUTOTUNE_ESPERA_PTT_MS
#define AUTOTUNE_ESPERA_PTT_MS       300
#endif

// ============================================================================
// ESTRUCTURA UI (snapshot para la DWIN)
// ============================================================================
struct EstadoUI {
    PayloadTramaA tramaA;
    PayloadTramaB tramaB;
    uint64_t frecuencia;
    float    azObjetivo;
    float    elObjetivo;
    bool     linkOk;
    bool     tx;
    uint8_t  modo;
    uint8_t  proto;
};

// ============================================================================
// PINES (MAESTRO ESP32-S3 N16R8)
// ============================================================================
// Pantalla DWIN
#define PIN_DWIN_RX        12
#define PIN_DWIN_TX        13

// Botonera física
#define PIN_BTN_SAVE       4
#define PIN_BTN_AUTOTUNE   5
#define PIN_M1_MAS         6
#define PIN_M1_MENOS       7
#define PIN_M2_MAS         15
#define PIN_M2_MENOS       16
#define PIN_BTN_PARKING    47
#define PIN_BTN_GUARDAR_LIMITES 48

// Reset de fábrica (movido de 48 a 45 en v1.0.17)
#define PIN_RESET_FISICO   45

// Optoacoplador PTT
#define PIN_OPTO_PTT       14

// Encoder manual
#define PIN_ENC_MAN_A      17
#define PIN_ENC_MAN_B      21

// CAT (transceptor)
#define PIN_CAT_RX         40
#define PIN_CAT_TX         41

// I2C del Maestro (SC16IS752 del rotor)
#define PIN_I2C_SDA        8
#define PIN_I2C_SCL        9
#define PIN_SC16_IRQ       1

// LEDs
#define PIN_LED_VERDE      42
#define PIN_LED_AZUL       39

// ============================================================================
// CONSTANTES LOCALES
// ============================================================================
#define INTERVALO_HEARTBEAT_MS        500
#define TIMEOUT_ENLACE_MAESTRO        10000
#define TIMEOUT_RESET_FABRICA_MS      10000
#define PERIODO_ACTUALIZACION_DWIN_MS 250
#define PERIODO_LOOP_MS               10
#define PERIODO_UI_MS                 25

#define SC16_XTAL_HZ_ROTOR    1843200UL
#define TAMANO_ROTOR_BUF      128
#define TAMANO_RESP_BUF       64

// ============================================================================
// OBJETOS GLOBALES
// ============================================================================
DNSServer     dnsServer;
WebServer     server(PUERTO_WEB_DEFECTO);
WiFiUDP       udp;
Preferences   prefs;
PantallaDWIN  pantalla;

// SC16IS752 del rotor (Maestro): bus Wire, canal A, dirección 0x48.
SC16IS752*    sc16Rotor = nullptr;

// ============================================================================
// SEGURIDAD
// ============================================================================
unsigned char claveAES[32];
uint32_t      hashClaveCRC32 = 0;
uint32_t      nonceActual    = 1;

char      esclavoIP_Str[16] = WIFI_IP_ESCLAVO_DEFECTO;
int       puertoActivo      = PUERTO_UDP_DEFECTO;
bool      modoConfiguracionAP = false;
IPAddress ipEsclavo;

// ============================================================================
// TELEMETRÍA Y ESTADO DEL TRANSCEPTOR
// ============================================================================
PayloadTramaA telemetriaA;
PayloadTramaB telemetriaB;

uint64_t frecuenciaCAT     = CAT_FREQ_DEFECTO_HZ;
float    targetAzimut      = 0.0f;
float    targetElevacion   = 0.0f;
volatile bool txActivoCAT  = false;
volatile bool errorComunicacion = true;
unsigned long ultimoPaqueteRecibido = 0;

// --- v1.0.17: estado del viento y parking (recibido del Esclavo) ---
float    windSpeedKmh     = 0.0f;
float    windDirDeg       = 0.0f;
uint8_t  windBearing      = 0;
bool     windValid        = false;
bool     windCaotico      = false;
bool     windRafaga       = false;
bool     windSensorError  = false;
uint8_t  parkingState     = 0;    // 0=IDLE 1=ACTIVO 2=FORZADO
uint8_t  parkingMotivo    = 0;    // 0=nada 1=viento 2=enlace 3=forzado
bool     heatOn           = false;

// --- v1.0.18: perfil de calibración activo (recibido del Esclavo) ---
uint8_t  perfilActivo     = 0;    // 0..4 (Perfil 1..5)

// Umbrales de viento (NVS, enviables al Esclavo)
float    windLimiteParkingKmh    = WIND_DEFAULT_PARKING_KMH;
float    windLimiteDesparkingKmh = WIND_DEFAULT_DESPARKING_KMH;
float    windToleranciaDeg       = WIND_DEFAULT_TOLERANCIA_DEG;

// ============================================================================
// CONFIGURACIÓN OPERATIVA (NVS)
// ============================================================================
uint8_t  modoAntenaActivo       = MODO_ARO_HF;
uint8_t  protocoloRotorConfig   = ROTOR_AUTO;
uint8_t  protocoloRotorDetectado = ROTOR_EASYCOMM2;
uint32_t baudiosRotorPC         = 9600;
float    maxAzimutDeg           = AZIMUT_MAX_DEFECTO;
float    maxElevacionDeg        = ELEVACION_MAX_DEFECTO;

Antena  antenas[MAX_ANTENAS];
uint8_t antenaActiva = 0;
uint8_t bandaActiva  = 7;

uint8_t       releMapAntena[MAX_ANTENAS];
MotorConfig   motorCfg[4];
EncoderConfig encoderCfg[8];
pcnt_unit_handle_t unidadEncoderManual = nullptr;
pcnt_channel_handle_t canalEncoderManual = nullptr;

// ============================================================================
// CONFIGURACIÓN CAT
// ============================================================================
uint8_t catCodec     = CAT_CIV;
int     baudiosCAT   = CAT_BAUDIOS_DEFECTO;
uint8_t direccionCIV = CAT_DIR_CIV_DEFECTO;
CatRadio catRadio;

#define FUENTE_CAT     0
#define FUENTE_MANUAL  1
volatile uint8_t fuenteFrecuencia = FUENTE_CAT;

// ============================================================================
// SEGURIDAD DE LA API WEB (HTTP Basic)
// ============================================================================
String webUser = WEB_USER_DEFECTO;
String webPass = WEB_PASS_DEFECTO;
bool   sistemaConfigurado = false;

// Configuración de estación (solo Maestro; NVS "master9300").
String indicativoUsuario;
String paisUsuario;
String locatorUsuario;
uint8_t regionIARUUsuario = 0;
bool locatorAutomaticoGPS = false;
String estadoConfigEstacion;
String textoEdicionEstacion;
String locatorCandidatoGPS;

enum CampoEdicionEstacion : uint8_t {
    ESTACION_CAMPO_INDICATIVO = 1,
    ESTACION_CAMPO_PAIS       = 2,
    ESTACION_CAMPO_REGION     = 3,
    ESTACION_CAMPO_LOCATOR    = 4
};

uint8_t campoEstacionEditando = 0;
uint8_t capaLetrasTeclado = 1;
uint8_t capaTecladoActual = 1;
unsigned long inicioCandidatoLocatorMs = 0;

// ============================================================================
// PTT: modo, QRP y optoacoplador
// ============================================================================
uint8_t pttModo       = PTT_MODO_AUTO;
bool    configRigQrp  = false;

// ============================================================================
// AUTOTUNE (máquina de estados no bloqueante)
// ============================================================================
#define AT_INACTIVO              0
#define AT_ESPERA_POTENCIA       1
#define AT_ESPERA_PTT            2
#define AT_ESPERANDO_ESCLAVO     3
#define AT_RESTAURANDO           4
#define AT_ESPERA_CONFIRMACION   5

#define AT_SOL_NINGUNA       0
#define AT_SOL_INICIAR       1
#define AT_SOL_FINALIZAR_OK  2
#define AT_SOL_ABORTAR       3
#define AT_SOL_CONFIRMAR     4

#define TIMEOUT_AUTOTUNE_MS                    20000UL
#define AT_ESPERA_RESTAURA_MS                  250
#define TIMEOUT_CONFIRMACION_AUTOTUNE_MS       30000UL

volatile uint8_t estadoAutotune    = AT_INACTIVO;
volatile uint8_t solicitudAutotune = AT_SOL_NINGUNA;
volatile bool    autotuneVistoOcupado = false;
unsigned long    tAutotune         = 0;
uint8_t          potenciaOriginal  = 0xFF;
bool             potenciaGuardada  = false;
bool             confirmacionAutotune  = false;
unsigned long    tConfirmacionAutotune = 0;

// ============================================================================
// SEMÁFOROS Y MUTEX
// ============================================================================
SemaphoreHandle_t mutexCom;
SemaphoreHandle_t mutexI2C;
SemaphoreHandle_t mutexEstado;
SemaphoreHandle_t mutexNVS;

static inline void estadoLock()   { xSemaphoreTakeRecursive(mutexEstado, portMAX_DELAY); }
static inline void estadoUnlock() { xSemaphoreGiveRecursive(mutexEstado); }
static inline void nvsLock()      { xSemaphoreTakeRecursive(mutexNVS, portMAX_DELAY); }
static inline void nvsUnlock()    { xSemaphoreGiveRecursive(mutexNVS); }

static inline float azTelemetria() {
    estadoLock(); float v = telemetriaA.angulo_brujula; estadoUnlock(); return v;
}
static inline float elTelemetria() {
    estadoLock(); float v = telemetriaA.angulo_elevacion; estadoUnlock(); return v;
}
static inline uint8_t estadoMotorTelemetria() {
    estadoLock(); uint8_t v = telemetriaA.estado_motor; estadoUnlock(); return v;
}
static inline void setFlagSistema(uint64_t flag) {
    estadoLock(); telemetriaA.flags_sistema |= flag; estadoUnlock();
}

// ============================================================================
// PROTOTIPOS
// ============================================================================

// --- SC16IS752 y rotor ---
void        detectarSC16IS752();
void        escanearBusI2C();

uint32_t    calcularCRC32(const uint8_t* datos, size_t len);
void        cifrarPaqueteGCM(const uint8_t* payload, size_t len, uint8_t* out);
bool        descifrarPaqueteGCM(const uint8_t* in, size_t len, uint8_t* out);

void        enviarComandoUDP(uint8_t codigo, int64_t v1 = 0, int64_t v2 = 0,
                             float az = 0.0f, float el = 0.0f, uint8_t param = 0);

uint8_t     detectarProtocoloLinea(const char* cmd);
void        procesarLineaRotor(char* linea);
void        leerPuertoRotorSC16();
void        ejecutarOrdenRotor(float az, float el, bool moverAz, bool moverEl);
bool        procesarExtensionAntena(const char* linea, char* resp);

// --- CAT, PTT, autotune ---
void        leerCAT();
void        activarPTT(bool activo);
void        setPotenciaRadio(uint8_t valor);
bool        hayPttPosible();

void        iniciarSecuenciaAutotune();
void        finalizarSecuenciaAutotune(bool abortadoPorError);
void        servicioAutotune();
void        solicitarAutotune(uint8_t solicitud);
bool        autotuneActivoAhora();

// --- Encoder y botones ---
void        inicializarEncoderManual();
void        leerEncoderManual();
void        procesarBotonesFisicos();

// --- Tareas FreeRTOS ---
void        tareaComunicacionUDP(void* pvParameters);
void        tareaPerifericosSerie(void* pvParameters);
void        tareaInterfazUsuario(void* pvParameters);

// --- NVS ---
void        hexStringToBytes(const String& hex, uint8_t* out, size_t len);
void        cargarConfiguracionNVS();
void        guardarConfiguracionNVS();
bool        guardarDatosEstacionNVS();
bool        guardarModoLocatorNVS();
void        actualizarDatosEstacionDWIN();
void        mostrarEstadoConfigEstacion(const char* texto);
bool        validarLocatorMaidenhead(const String& locator);
String      normalizarLocatorMaidenhead(const String& locator);
bool        calcularLocatorMaidenhead(double latitud, double longitud, String& locator);
void        actualizarLocatorAutomatico(const PayloadTramaB& gps);
void        iniciarEdicionEstacion(uint8_t campo);
void        procesarTecladoTexto(uint16_t valor);
void        procesarTecladoNumerico(uint16_t valor);
void        aceptarEdicionEstacion();
void        cargarWindConfigNVS();
void        guardarWindConfigNVS();
void        inicializarAntenasPorDefecto();
void        cargarAntenasNVS();
void        guardarAntenasNVS();
void        aplicarAntenaActiva(uint8_t idAntena);
void        aplicarBandaActiva(uint8_t idxBanda);
void        inicializarReleMapPorDefecto();
void        cargarReleMapNVS();
void        guardarReleMapNVS();
void        inicializarMotorCfgPorDefecto();
void        cargarMotorCfgNVS();
void        guardarMotorCfgNVS();
void        inicializarEncoderCfgPorDefecto();
void        cargarEncoderCfgNVS();
void        guardarEncoderCfgNVS();

// --- Portal, API y envío de config ---
void        iniciarPortalCautivo();
void        registrarRutasWeb();
void        procesarTramaRecibida(const uint8_t* decOut, size_t payloadLen);
void        enviarConfigAlEsclavo();
void        enviarAntenasAlEsclavo();
void        enviarReleMapAlEsclavo();
void        enviarMotoresAlEsclavo();
void        enviarEncodersAlEsclavo();
void        enviarClaveAESAlEsclavo();
void        enviarRedAlEsclavo();
void        enviarWindConfigAlEsclavo();
// ============================================================================
// SC16IS752 DEL ROTOR
// ============================================================================
void detectarSC16IS752() {
    static const uint8_t candidatas[2] = { I2C_ADDR_SC16IS752_DEFECTO,
                                            I2C_ADDR_SC16IS752_ALT };
    for (uint8_t i = 0; i < 2; i++) {
        Wire.beginTransmission(candidatas[i]);
        if (Wire.endTransmission() == 0) {
            Serial.printf("SC16IS752 rotor detectado en 0x%02X\n", candidatas[i]);
            return;
        }
    }
    Serial.println("SC16IS752 rotor NO detectado (se usará 0x48)");
}

void escanearBusI2C() {
    Serial.print("I2C bus Maestro:");
    uint8_t encontrados = 0;
    for (uint8_t dir = 1; dir < 127; dir++) {
        Wire.beginTransmission(dir);
        if (Wire.endTransmission() == 0) {
            Serial.printf(" 0x%02X", dir);
            encontrados++;
        }
    }
    if (encontrados == 0) Serial.print(" (ningún dispositivo)");
    Serial.println();
}

// ============================================================================
// SEGURIDAD UDP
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

void cifrarPaqueteGCM(const uint8_t* payload, size_t len, uint8_t* out) {
    uint8_t iv[TAMANO_IV_GCM];
    esp_fill_random(iv, TAMANO_IV_GCM);
    memcpy(out, iv, TAMANO_IV_GCM);
    mbedtls_gcm_context gcm;
    mbedtls_gcm_init(&gcm);
    mbedtls_gcm_setkey(&gcm, MBEDTLS_CIPHER_ID_AES, claveAES, 256);
    mbedtls_gcm_crypt_and_tag(&gcm, MBEDTLS_GCM_ENCRYPT, len, iv, TAMANO_IV_GCM,
                              NULL, 0, payload, out + TAMANO_IV_GCM,
                              TAMANO_TAG_GCM, out + TAMANO_IV_GCM + len);
    mbedtls_gcm_free(&gcm);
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

void enviarComandoUDP(uint8_t codigo, int64_t v1, int64_t v2,
                      float az, float el, uint8_t param) {
    if (modoConfiguracionAP) return;
    if (WiFi.status() != WL_CONNECTED) return;

    estadoLock();
    PayloadComando cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.nonce           = (codigo == CMD_RESYNC) ? 1 : nonceActual++;
    cmd.hashClave       = hashClaveCRC32;
    cmd.codigoComando   = codigo;
    cmd.paramByte       = param;
    cmd.modoAntena      = modoAntenaActivo;
    cmd.frecuencia      = frecuenciaCAT;
    cmd.valor1          = v1;
    cmd.valor2          = v2;
    cmd.anguloAzimut    = az;
    cmd.anguloElevacion = el;

    uint8_t pkt[TAMANO_PAQUETE_UDP_MAX];
    cifrarPaqueteGCM((uint8_t*)&cmd, sizeof(cmd), pkt);
    estadoUnlock();

    xSemaphoreTake(mutexCom, portMAX_DELAY);
    if (udp.beginPacket(ipEsclavo, puertoActivo)) {
        udp.write(pkt, TAMANO_IV_GCM + sizeof(cmd) + TAMANO_TAG_GCM);
        udp.endPacket();
    }
    xSemaphoreGive(mutexCom);
}

// ============================================================================
// PARSER MULTIPROTOCOLO DE ROTOR
// ============================================================================
static char    rotorBuf[TAMANO_ROTOR_BUF];
static uint8_t rotorIdx = 0;
static float   hygainPendingAz = -1.0f;

void ejecutarOrdenRotor(float az, float el, bool moverAz, bool moverEl) {
    if (autotuneActivoAhora()) return;

    estadoLock();
    bool bandaOk = (bandaActiva >= NUM_BANDAS_TOTALES) ||
                   bandaActivaEnAntena(antenaActiva, bandaActiva);
    uint8_t modo = modoAntenaActivo;
    float nuevoAz = targetAzimut;
    float nuevoEl = targetElevacion;
    if (moverAz) nuevoAz = constrainFloat(az, 0.0f, maxAzimutDeg);
    if (moverEl) nuevoEl = constrainFloat(el, 0.0f, maxElevacionDeg);
    if (bandaOk) {
        targetAzimut    = nuevoAz;
        targetElevacion = nuevoEl;
    }
    estadoUnlock();
    if (!bandaOk) return;

    if (modo == MODO_SATELITE_AZEL && moverAz && moverEl) {
        enviarComandoUDP(CMD_MOVER_SATELITE, 0, 0, nuevoAz, nuevoEl);
    } else if (moverAz) {
        enviarComandoUDP(CMD_MOVER_M3, 0, 0, nuevoAz, 0.0f);
    } else if (moverEl && modo == MODO_SATELITE_AZEL) {
        enviarComandoUDP(CMD_MOVER_M4, 0, 0, 0.0f, nuevoEl);
    }
}

uint8_t detectarProtocoloLinea(const char* cmd) {
    if (protocoloRotorConfig != ROTOR_AUTO) return protocoloRotorConfig;

    if (strncmp(cmd, "AZ", 2) == 0 || strncmp(cmd, "EL", 2) == 0 ||
        strncmp(cmd, "ML", 2) == 0 || strncmp(cmd, "MR", 2) == 0 ||
        strncmp(cmd, "MU", 2) == 0 || strncmp(cmd, "MD", 2) == 0 ||
        strncmp(cmd, "SA", 2) == 0 || strncmp(cmd, "SE", 2) == 0 ||
        strncmp(cmd, "VE", 2) == 0) {
        protocoloRotorDetectado = ROTOR_EASYCOMM2;
    } else if (strncmp(cmd, "AP1", 3) == 0 || strncmp(cmd, "AI1", 3) == 0 ||
               strncmp(cmd, "AM1", 3) == 0 || cmd[0] == ';') {
        protocoloRotorDetectado = ROTOR_HYGAIN_DCU1;
    } else if (cmd[0] == 'W' || cmd[0] == 'M' || cmd[0] == 'C' ||
               cmd[0] == 'L' || cmd[0] == 'R' || cmd[0] == 'U' || cmd[0] == 'D') {
        protocoloRotorDetectado = ROTOR_YAESU_GS232;
    } else if ((cmd[0] == 'A' || cmd[0] == 'E') &&
               (isdigit((unsigned char)cmd[1]) || cmd[1] == '\0')) {
        protocoloRotorDetectado = ROTOR_M2_ORION;
    }
    return protocoloRotorDetectado;
}

bool procesarExtensionAntena(const char* linea, char* resp) {
    if (strncmp(linea, "AN", 2) == 0) {
        if (linea[2] == '?') {
            snprintf(resp, TAMANO_RESP_BUF, "AN%u;\n", antenaActiva);
            sc16Rotor->print(resp);
            return true;
        }
        int id = atoi(linea + 2);
        if (id >= 0 && id < MAX_ANTENAS) {
            aplicarAntenaActiva((uint8_t)id);
            enviarComandoUDP(CMD_SET_ANTENA, 0, 0, 0.0f, 0.0f, (uint8_t)id);
            snprintf(resp, TAMANO_RESP_BUF, "AN%u;\n", antenaActiva);
            sc16Rotor->print(resp);
        } else {
            sc16Rotor->print("ANERR;\n");
        }
        return true;
    }
    if (strncmp(linea, "AB", 2) == 0) {
        if (linea[2] == '?') {
            snprintf(resp, TAMANO_RESP_BUF, "AB%u;\n", bandaActiva);
            sc16Rotor->print(resp);
            return true;
        }
        int idx = atoi(linea + 2);
        if (idx >= 0 && idx < NUM_BANDAS_TOTALES) {
            aplicarBandaActiva((uint8_t)idx);
            enviarComandoUDP(CMD_SET_BANDA, 0, 0, 0.0f, 0.0f, (uint8_t)idx);
            snprintf(resp, TAMANO_RESP_BUF, "AB%u;\n", bandaActiva);
            sc16Rotor->print(resp);
        } else {
            sc16Rotor->print("ABERR;\n");
        }
        return true;
    }
    if (strncmp(linea, "AX", 2) == 0) {
        if (linea[2] == '?') {
            estadoLock();
            uint32_t mascara = antenas[antenaActiva].bandasActivas;
            estadoUnlock();
            snprintf(resp, TAMANO_RESP_BUF, "AX%u,%08lX;\n", antenaActiva,
                     (unsigned long)mascara);
            sc16Rotor->print(resp);
            return true;
        }
        int id = 0, idx = 0, act = 0;
        if (sscanf(linea + 2, "%d,%d,%d", &id, &idx, &act) == 3) {
            if (id >= 0 && id < MAX_ANTENAS && idx >= 0 && idx < NUM_BANDAS_TOTALES) {
                estadoLock();
                setBandaEnAntena((uint8_t)id, (uint8_t)idx, act != 0);
                estadoUnlock();
                guardarAntenasNVS();
                enviarComandoUDP(CMD_SET_BANDA_ANTENA, id, idx, 0.0f, 0.0f,
                                 (uint8_t)(act != 0));
                sc16Rotor->print("AXOK;\n");
            } else {
                sc16Rotor->print("AXERR;\n");
            }
        } else {
            sc16Rotor->print("AXERR;\n");
        }
        return true;
    }
    if (strncmp(linea, "AM", 2) == 0) {
        if (linea[2] == '?') {
            estadoLock();
            uint8_t motores = antenas[antenaActiva].motores;
            estadoUnlock();
            snprintf(resp, TAMANO_RESP_BUF, "AM%u,%u;\n", antenaActiva, motores);
            sc16Rotor->print(resp);
            return true;
        }
        int id = 0, mask = 0;
        if (sscanf(linea + 2, "%d,%d", &id, &mask) == 2) {
            if (id >= 0 && id < MAX_ANTENAS) {
                estadoLock();
                bool ok = setMotoresAntena((uint8_t)id, (uint8_t)mask);
                estadoUnlock();
                if (ok) {
                    guardarAntenasNVS();
                    enviarComandoUDP(CMD_SET_MOTORES_ANTENA, id, mask);
                    sc16Rotor->print("AMOK;\n");
                } else {
                    sc16Rotor->print("AMERR;\n");
                }
            } else {
                sc16Rotor->print("AMERR;\n");
            }
        } else {
            sc16Rotor->print("AMERR;\n");
        }
        return true;
    }
    return false;
}

void procesarLineaRotor(char* linea) {
    while (*linea == ' ' || *linea == '\r' || *linea == '\n') linea++;
    size_t len = strlen(linea);
    while (len > 0 && (linea[len-1] == '\r' || linea[len-1] == '\n' || linea[len-1] == ' ')) {
        linea[--len] = '\0';
    }
    if (len == 0) return;
    for (size_t i = 0; i < len; i++) linea[i] = toupper((unsigned char)linea[i]);

    char resp[TAMANO_RESP_BUF];
    if (procesarExtensionAntena(linea, resp)) return;

    uint8_t proto = detectarProtocoloLinea(linea);

    if (proto == ROTOR_EASYCOMM2) {
        if (strcmp(linea, "VE") == 0) {
            snprintf(resp, sizeof(resp), "VE%s\n", VERSION_FIRMWARE);
            sc16Rotor->print(resp);
            return;
        }
        if (strcmp(linea, "SA") == 0 || strcmp(linea, "SE") == 0) {
            enviarComandoUDP(CMD_STOP_ALL);
            return;
        }
        if (strcmp(linea, "ML") == 0) { ejecutarOrdenRotor(0.0f, targetElevacion, true, false); return; }
        if (strcmp(linea, "MR") == 0) { ejecutarOrdenRotor(maxAzimutDeg, targetElevacion, true, false); return; }
        if (strcmp(linea, "MU") == 0) { ejecutarOrdenRotor(targetAzimut, maxElevacionDeg, false, true); return; }
        if (strcmp(linea, "MD") == 0) { ejecutarOrdenRotor(targetAzimut, 0.0f, false, true); return; }
        char* pAz = strstr(linea, "AZ");
        char* pEl = strstr(linea, "EL");
        bool hasAzVal = (pAz && isdigit((unsigned char)*(pAz + 2)));
        bool hasElVal = (pEl && isdigit((unsigned char)*(pEl + 2)));
        if (hasAzVal || hasElVal) {
            float az = hasAzVal ? atof(pAz + 2) : targetAzimut;
            float el = hasElVal ? atof(pEl + 2) : targetElevacion;
            ejecutarOrdenRotor(az, el, hasAzVal, hasElVal);
        } else if (pAz || pEl) {
            float elActual = (modoAntenaActivo == MODO_SATELITE_AZEL) ? elTelemetria() : 0.0f;
            snprintf(resp, sizeof(resp), "AZ%.1f EL%.1f\n", azTelemetria(), elActual);
            sc16Rotor->print(resp);
        }
    } else if (proto == ROTOR_YAESU_GS232) {
        if (strcmp(linea, "C2") == 0) {
            int elInt = (modoAntenaActivo == MODO_SATELITE_AZEL) ? (int)roundf(elTelemetria()) : 0;
            snprintf(resp, sizeof(resp), "AZ=%03d EL=%03d\r\n",
                     (int)roundf(azTelemetria()), elInt);
            sc16Rotor->print(resp);
        } else if (strcmp(linea, "C") == 0) {
            snprintf(resp, sizeof(resp), "AZ=%03d\r\n", (int)roundf(azTelemetria()));
            sc16Rotor->print(resp);
        } else if (linea[0] == 'W' && len >= 4) {
            float az = atof(linea + 1);
            char* pSpace = strchr(linea + 1, ' ');
            float el = pSpace ? atof(pSpace + 1) : targetElevacion;
            ejecutarOrdenRotor(az, el, true, (pSpace != nullptr));
        } else if (linea[0] == 'M' && len >= 2) {
            ejecutarOrdenRotor(atof(linea + 1), targetElevacion, true, false);
        } else if (linea[0] == 'S') {
            enviarComandoUDP(CMD_STOP_ALL);
        } else if (linea[0] == 'L') {
            ejecutarOrdenRotor(0.0f, targetElevacion, true, false);
        } else if (linea[0] == 'R') {
            ejecutarOrdenRotor(maxAzimutDeg, targetElevacion, true, false);
        } else if (linea[0] == 'U') {
            ejecutarOrdenRotor(targetAzimut, maxElevacionDeg, false, true);
        } else if (linea[0] == 'D') {
            ejecutarOrdenRotor(targetAzimut, 0.0f, false, true);
        }
    } else if (proto == ROTOR_HYGAIN_DCU1) {
        if (strncmp(linea, "AI1", 3) == 0) {
            snprintf(resp, sizeof(resp), ";%03d", (int)roundf(azTelemetria()));
            sc16Rotor->print(resp);
        } else if (strncmp(linea, "AP1", 3) == 0) {
            hygainPendingAz = atof(linea + 3);
            ejecutarOrdenRotor(hygainPendingAz, targetElevacion, true, false);
        } else if (strncmp(linea, "AM1", 3) == 0 && hygainPendingAz >= 0.0f) {
            ejecutarOrdenRotor(hygainPendingAz, targetElevacion, true, false);
            hygainPendingAz = -1.0f;
        } else if (linea[0] == ';') {
            enviarComandoUDP(CMD_STOP_ALL);
        }
    } else if (proto == ROTOR_M2_ORION) {
        uint8_t est = estadoMotorTelemetria();
        int mov = (est == MOTOR_MOVIENDO_M3 || est == MOTOR_MOVIENDO_M4) ? 1 : 0;
        if (strcmp(linea, "S") == 0) {
            enviarComandoUDP(CMD_STOP_ALL);
        } else if (strcmp(linea, "A") == 0) {
            snprintf(resp, sizeof(resp), "A=%.1f S=%d\r\n", azTelemetria(), mov);
            sc16Rotor->print(resp);
        } else if (strcmp(linea, "E") == 0) {
            float elActual = (modoAntenaActivo == MODO_SATELITE_AZEL) ? elTelemetria() : 0.0f;
            snprintf(resp, sizeof(resp), "E=%.1f S=%d\r\n", elActual, mov);
            sc16Rotor->print(resp);
        } else if (linea[0] == 'A' && isdigit((unsigned char)linea[1])) {
            ejecutarOrdenRotor(atof(linea + 1), targetElevacion, true, false);
        } else if (linea[0] == 'E' && isdigit((unsigned char)linea[1])) {
            ejecutarOrdenRotor(targetAzimut, atof(linea + 1), false, true);
        }
    }
}

void leerPuertoRotorSC16() {
    if (!sc16Rotor) return;
    while (sc16Rotor->available() > 0) {
        int c = sc16Rotor->read();
        if (c < 0) break;
        if (c == '\r' || c == '\n' || c == ';') {
            if (c == ';' && rotorIdx < TAMANO_ROTOR_BUF - 1)
                rotorBuf[rotorIdx++] = ';';
            rotorBuf[rotorIdx] = '\0';
            if (rotorIdx > 0) procesarLineaRotor(rotorBuf);
            rotorIdx = 0;
        } else if (rotorIdx < TAMANO_ROTOR_BUF - 2) {
            rotorBuf[rotorIdx++] = (char)c;
        } else {
            rotorIdx = 0;
        }
    }
}

// ============================================================================
// PTT Y POTENCIA
// ============================================================================
void setPotenciaRadio(uint8_t valor) {
    if (!catRadio.fijarPotencia(valor)) {
        static bool avisado = false;
        if (!avisado) {
            Serial.println("CAT: este protocolo no permite cambiar la potencia");
            avisado = true;
        }
    }
}

bool hayPttPosible() {
    if (pttModo == PTT_MODO_OPTO)  return true;
    if (pttModo == PTT_MODO_AMBOS) return true;
    return catRadio.hayPtt();
}

void activarPTT(bool activo) {
    txActivoCAT = activo;
    bool usarCat  = false;
    bool usarOpto = false;

    switch (pttModo) {
        case PTT_MODO_CAT:   usarCat  = true; break;
        case PTT_MODO_OPTO:  usarOpto = true; break;
        case PTT_MODO_AMBOS: usarCat = true; usarOpto = true; break;
        case PTT_MODO_AUTO:
        default:
            if (catRadio.hayPtt()) usarCat  = true;
            else                   usarOpto = true;
            break;
    }

    if (usarOpto) {
        digitalWrite(PIN_OPTO_PTT, activo ? HIGH : LOW);
    }
    if (usarCat) {
        if (!catRadio.ptt(activo)) {
            static bool avisado = false;
            if (!avisado) {
                Serial.println(catRadio.codec() == CAT_AUTO
                    ? "CAT: sin equipo detectado; el PTT debe hacerse a mano"
                    : "CAT: este protocolo no permite PTT por software");
                avisado = true;
            }
        }
    }
}

// ============================================================================
// FRECUENCIA Y CAT
// ============================================================================
static void aplicarFrecuencia(uint64_t hz, bool moverAro) {
    if (hz < CAT_FREQ_MIN_HZ || hz > CAT_FREQ_MAX_HZ) return;

    bool compatible = true;
    estadoLock();
    frecuenciaCAT = hz;
    int8_t idxB = bandaPorFrecuencia(hz);
    if (idxB >= 0) {
        bandaActiva = (uint8_t)idxB;
        if (!bandaActivaEnAntena(antenaActiva, bandaActiva)) {
            telemetriaA.flags_sistema |= FLAG_BANDA_NO_COMPATIBLE;
            compatible = false;
        } else {
            telemetriaA.flags_sistema &= ~FLAG_BANDA_NO_COMPATIBLE;
        }
    }
    estadoUnlock();

    if (!compatible) {
        solicitarAutotune(AT_SOL_ABORTAR);
        if (txActivoCAT) activarPTT(false);
        Serial.println("Banda no compatible con la antena activa");
    } else if (moverAro && modoAntenaActivo == MODO_ARO_HF && !autotuneActivoAhora()) {
        enviarComandoUDP(CMD_MOVER_C1);
    }
    enviarComandoUDP(CMD_SET_FRECUENCIA, 0, 0, 0.0f, 0.0f, 0);
}

void leerCAT() {
    if (fuenteFrecuencia != FUENTE_CAT) return;
    uint64_t nuevaFreq = 0;
    if (!catRadio.poll(&nuevaFreq)) return;
    aplicarFrecuencia(nuevaFreq, true);
}

// ============================================================================
// AUTOTUNE (máquina de estados no bloqueante) — funciones auxiliares
// ============================================================================
bool autotuneActivoAhora() {
    return estadoAutotune != AT_INACTIVO;
}

void solicitarAutotune(uint8_t solicitud) {
    if (solicitud == AT_SOL_INICIAR) {
        if (estadoAutotune == AT_ESPERA_CONFIRMACION) {
            solicitudAutotune = AT_SOL_CONFIRMAR;
            return;
        }
        if (solicitudAutotune == AT_SOL_NINGUNA && estadoAutotune == AT_INACTIVO) {
            solicitudAutotune = AT_SOL_INICIAR;
        }
    } else {
        solicitudAutotune = solicitud;
    }
}

void iniciarSecuenciaAutotune() {
    if (estadoAutotune != AT_INACTIVO) return;
    if (modoAntenaActivo != MODO_ARO_HF) return;
    if (errorComunicacion) return;
    if (!antenaPuedeSintonizar(antenaActiva)) return;
    if (!hayPttPosible()) {
        Serial.println("AUTOTUNE cancelado: no hay CAT ni OPTO para controlar el PTT");
        return;
    }

    if (configRigQrp) {
        Serial.println("AUTOTUNE: rig QRP (<=12 W), no se baja potencia");
        potenciaGuardada = false;
        autotuneVistoOcupado = false;
        tAutotune      = millis();
        estadoAutotune = AT_ESPERA_PTT;
        return;
    }

    if (catRadio.soportaPotencia()) {
        potenciaGuardada = true;
        potenciaOriginal = (catCodec == CAT_CIV) ? CAT_CIV_POTENCIA_MAX
                                                 : CAT_ASCII_POTENCIA_MAX;
        setPotenciaRadio((catCodec == CAT_CIV) ? AUTOTUNE_POTENCIA_BAJA_CIV
                                               : AUTOTUNE_POTENCIA_BAJA_ASCII);
        autotuneVistoOcupado = false;
        tAutotune      = millis();
        estadoAutotune = AT_ESPERA_POTENCIA;
        Serial.println("AUTOTUNE: bajando potencia por CAT");
        return;
    }

    Serial.println("AUTOTUNE: el rig no tiene CAT de potencia. "
                   "BAJA POTENCIA manualmente y pulsa AUTOTUNE de nuevo.");
    confirmacionAutotune     = true;
    tConfirmacionAutotune    = millis();
    potenciaGuardada         = false;
    autotuneVistoOcupado     = false;
    estadoAutotune           = AT_ESPERA_CONFIRMACION;
}

void finalizarSecuenciaAutotune(bool abortadoPorError) {
    if (estadoAutotune == AT_INACTIVO) return;
    activarPTT(false);
    tAutotune      = millis();
    estadoAutotune = AT_RESTAURANDO;
    if (abortadoPorError) Serial.println("AUTOTUNE ABORTADO");
}
// ============================================================================
// AUTOTUNE — servicio
// ============================================================================
void servicioAutotune() {
    uint8_t sol = solicitudAutotune;
    if (sol != AT_SOL_NINGUNA) solicitudAutotune = AT_SOL_NINGUNA;
    if (sol == AT_SOL_INICIAR) {
        iniciarSecuenciaAutotune();
    } else if (sol == AT_SOL_CONFIRMAR) {
        if (estadoAutotune == AT_ESPERA_CONFIRMACION) {
            Serial.println("AUTOTUNE: confirmado por el operador, arrancando");
            confirmacionAutotune = false;
            tAutotune      = millis();
            estadoAutotune = AT_ESPERA_PTT;
        }
    } else if (sol == AT_SOL_FINALIZAR_OK) {
        finalizarSecuenciaAutotune(false);
    } else if (sol == AT_SOL_ABORTAR) {
        finalizarSecuenciaAutotune(true);
    }

    switch (estadoAutotune) {
        case AT_ESPERA_POTENCIA:
            if (millis() - tAutotune >= AUTOTUNE_ESPERA_POTENCIA_MS) {
                activarPTT(true);
                tAutotune      = millis();
                estadoAutotune = AT_ESPERA_PTT;
            }
            break;
        case AT_ESPERA_PTT:
            if (millis() - tAutotune >= AUTOTUNE_ESPERA_PTT_MS) {
                enviarComandoUDP(CMD_AUTOTUNE);
                tAutotune      = millis();
                estadoAutotune = AT_ESPERANDO_ESCLAVO;
            }
            break;
        case AT_ESPERANDO_ESCLAVO:
            if (millis() - tAutotune > TIMEOUT_AUTOTUNE_MS) {
                Serial.println("AUTOTUNE: timeout esperando al Esclavo");
                finalizarSecuenciaAutotune(true);
            }
            break;
        case AT_RESTAURANDO:
            if (millis() - tAutotune >= AT_ESPERA_RESTAURA_MS) {
                if (potenciaGuardada) setPotenciaRadio(potenciaOriginal);
                potenciaGuardada = false;
                estadoAutotune   = AT_INACTIVO;
                Serial.println("AUTOTUNE: finalizado");
            }
            break;
        case AT_ESPERA_CONFIRMACION:
            if (millis() - tConfirmacionAutotune > TIMEOUT_CONFIRMACION_AUTOTUNE_MS) {
                Serial.println("AUTOTUNE: confirmación no recibida, cancelado");
                confirmacionAutotune = false;
                estadoAutotune       = AT_INACTIVO;
            }
            break;
        default:
            break;
    }
}

// ============================================================================
// ENCODER MANUAL
// ============================================================================
void inicializarEncoderManual() {
    pcnt_unit_config_t unitConfig = {};
    unitConfig.low_limit = -32768;
    unitConfig.high_limit = 32767;
    ESP_ERROR_CHECK(pcnt_new_unit(&unitConfig, &unidadEncoderManual));

    pcnt_chan_config_t channelConfig = {};
    channelConfig.edge_gpio_num = PIN_ENC_MAN_A;
    channelConfig.level_gpio_num = PIN_ENC_MAN_B;
    ESP_ERROR_CHECK(pcnt_new_channel(unidadEncoderManual, &channelConfig,
                                     &canalEncoderManual));
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(
        canalEncoderManual, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
        PCNT_CHANNEL_EDGE_ACTION_DECREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(
        canalEncoderManual, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
        PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
    ESP_ERROR_CHECK(pcnt_unit_enable(unidadEncoderManual));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(unidadEncoderManual));
    ESP_ERROR_CHECK(pcnt_unit_start(unidadEncoderManual));
}

void leerEncoderManual() {
    int pulsos = 0;
    ESP_ERROR_CHECK(pcnt_unit_get_count(unidadEncoderManual, &pulsos));
    if (abs(pulsos) < 4) return;
    ESP_ERROR_CHECK(pcnt_unit_clear_count(unidadEncoderManual));
    if (autotuneActivoAhora()) return;

    float deltaDeg = (float)pulsos / 4.0f;
    estadoLock();
    targetAzimut = fmodf(targetAzimut + deltaDeg + maxAzimutDeg, maxAzimutDeg);
    float nuevoAz = targetAzimut;
    estadoUnlock();
    enviarComandoUDP(CMD_MOVER_M3, 0, 0, nuevoAz, 0.0f);
}

// ============================================================================
// BOTONES FÍSICOS
// ============================================================================
struct EstadoBoton {
    uint8_t pin; int64_t pasoC1; int64_t pasoC2;
    unsigned long tInicio; unsigned long tUltimo;
};

EstadoBoton botonesManuales[4] = {
    {PIN_M1_MAS,   50,   0, 0, 0}, {PIN_M1_MENOS, -50,   0, 0, 0},
    {PIN_M2_MAS,    0,  50, 0, 0}, {PIN_M2_MENOS,   0, -50, 0, 0}
};

static bool          btnSavePresionado = false;
static bool          btnAutotunePresionado = false;
static bool          btnParkingPresionado = false;
static bool          btnGuardarLimitesPresionado = false;
static unsigned long btnSaveTiempo = 0;
static unsigned long btnAutotuneTiempo = 0;
static unsigned long btnParkingTiempo = 0;
static unsigned long btnGuardarLimitesTiempo = 0;

void procesarBotonesFisicos() {
    unsigned long ahora = millis();

    // Botones manuales C1/C2 (pulsación corta o mantenida)
    for (int i = 0; i < 4; i++) {
        if (digitalRead(botonesManuales[i].pin) == LOW) {
            if (botonesManuales[i].tInicio == 0) {
                enviarComandoUDP(CMD_MOVER_MANUAL,
                                 botonesManuales[i].pasoC1,
                                 botonesManuales[i].pasoC2);
                botonesManuales[i].tInicio = ahora;
                botonesManuales[i].tUltimo = ahora;
            } else if (ahora - botonesManuales[i].tInicio > 600 &&
                       ahora - botonesManuales[i].tUltimo > 100) {
                enviarComandoUDP(CMD_MOVER_MANUAL,
                                 botonesManuales[i].pasoC1,
                                 botonesManuales[i].pasoC2);
                botonesManuales[i].tUltimo = ahora;
            }
        } else {
            botonesManuales[i].tInicio = 0;
        }
    }

    // Botón SAVE
    bool saveAhora = (digitalRead(PIN_BTN_SAVE) == LOW);
    if (saveAhora && !btnSavePresionado) {
        btnSavePresionado = true;
        btnSaveTiempo = ahora;
    } else if (!saveAhora && btnSavePresionado) {
        if (ahora - btnSaveTiempo > 40) enviarComandoUDP(CMD_SAVE);
        btnSavePresionado = false;
    }

    // Botón AUTOTUNE
    bool autoAhora = (digitalRead(PIN_BTN_AUTOTUNE) == LOW);
    if (autoAhora && !btnAutotunePresionado) {
        btnAutotunePresionado = true;
        btnAutotuneTiempo = ahora;
    } else if (!autoAhora && btnAutotunePresionado) {
        if (ahora - btnAutotuneTiempo > 40) solicitarAutotune(AT_SOL_INICIAR);
        btnAutotunePresionado = false;
    }

    // Botón PARKING (toggle)
    bool parkAhora = (digitalRead(PIN_BTN_PARKING) == LOW);
    if (parkAhora && !btnParkingPresionado) {
        btnParkingPresionado = true;
        btnParkingTiempo = ahora;
    } else if (!parkAhora && btnParkingPresionado) {
        if (ahora - btnParkingTiempo > 40) {
            if (parkingState == 2) {
                enviarComandoUDP(CMD_DESPARKING);
            } else if (parkingState == 0) {
                enviarComandoUDP(CMD_FORZAR_PARKING);
            } else {
                Serial.println("PARKING: activo por viento/enlace, espera");
            }
        }
        btnParkingPresionado = false;
    }

    // Botón GUARDAR LÍMITES
    bool guardarAhora = (digitalRead(PIN_BTN_GUARDAR_LIMITES) == LOW);
    if (guardarAhora && !btnGuardarLimitesPresionado) {
        btnGuardarLimitesPresionado = true;
        btnGuardarLimitesTiempo = ahora;
    } else if (!guardarAhora && btnGuardarLimitesPresionado) {
        if (ahora - btnGuardarLimitesTiempo > 40) {
            enviarWindConfigAlEsclavo();
            Serial.println("VIENTO: umbrales enviados al Esclavo");
        }
        btnGuardarLimitesPresionado = false;
    }
}

// ============================================================================
// SETUP
// ============================================================================
void setup() {
    Serial.begin(115200);
    delay(100);
    Serial.println("\n=== CONTROLLER 9300 ARO/SAT - MAESTRO v" VERSION_FIRMWARE " ===");

    // --- Pines ---
    pinMode(PIN_LED_VERDE, OUTPUT);
    pinMode(PIN_LED_AZUL, OUTPUT);
    pinMode(PIN_RESET_FISICO, INPUT_PULLUP);
    pinMode(PIN_OPTO_PTT, OUTPUT);
    digitalWrite(PIN_OPTO_PTT, LOW);
    pinMode(PIN_BTN_SAVE, INPUT_PULLUP);
    pinMode(PIN_BTN_AUTOTUNE, INPUT_PULLUP);
    pinMode(PIN_M1_MAS, INPUT_PULLUP);
    pinMode(PIN_M1_MENOS, INPUT_PULLUP);
    pinMode(PIN_M2_MAS, INPUT_PULLUP);
    pinMode(PIN_M2_MENOS, INPUT_PULLUP);
    pinMode(PIN_BTN_PARKING, INPUT_PULLUP);
    pinMode(PIN_BTN_GUARDAR_LIMITES, INPUT_PULLUP);
    digitalWrite(PIN_LED_VERDE, HIGH);

    // --- Mutex ---
    mutexCom    = xSemaphoreCreateMutex();
    mutexI2C    = xSemaphoreCreateMutex();
    mutexEstado = xSemaphoreCreateRecursiveMutex();
    mutexNVS    = xSemaphoreCreateRecursiveMutex();
    if (!mutexCom || !mutexI2C || !mutexEstado || !mutexNVS) {
        Serial.println("ERROR CRÍTICO: no se pudieron crear los mutex");
        while (true) { delay(1000); }
    }

    // --- Bus I2C y SC16IS752 del rotor ---
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);
    detectarSC16IS752();
    escanearBusI2C();
    sc16Rotor = new SC16IS752(Wire, I2C_ADDR_SC16IS752_DEFECTO, 0, &mutexI2C);

    // --- Pantalla DWIN ---
    pantalla.begin(Serial2, PIN_DWIN_RX, PIN_DWIN_TX, 115200);

    // --- Encoder manual ---
    inicializarEncoderManual();

    // --- Rutas web (se registran antes de iniciar el servidor) ---
    registrarRutasWeb();

    // --- NVS: primera vez o cargar configuración ---
    nvsLock();
    prefs.begin("master9300", true);
    bool configurado = prefs.getBool("ok", false);
    prefs.end();
    nvsUnlock();
    sistemaConfigurado = configurado;

    if (!configurado) {
        Serial.println("Primera vez: inicializando valores por defecto");
        inicializarAntenasPorDefecto();
        guardarAntenasNVS();
        inicializarReleMapPorDefecto();
        guardarReleMapNVS();
        inicializarMotorCfgPorDefecto();
        guardarMotorCfgNVS();
        inicializarEncoderCfgPorDefecto();
        guardarEncoderCfgNVS();
        guardarConfiguracionNVS();
        guardarDatosEstacionNVS();
        guardarWindConfigNVS();
        iniciarPortalCautivo();
    } else {
        cargarConfiguracionNVS();
        cargarAntenasNVS();
        cargarReleMapNVS();
        cargarMotorCfgNVS();
        cargarEncoderCfgNVS();
        cargarWindConfigNVS();

        // --- CAT ---
        catRadio.begin(&Serial1, PIN_CAT_RX, PIN_CAT_TX,
                       baudiosCAT, catCodec, direccionCIV);
        if (catCodec == CAT_AUTO) {
            uint8_t detectado = CAT_AUTO;
            if (catRadio.sondear(&detectado)) {
                catCodec = detectado;
                guardarConfiguracionNVS();
                Serial.printf("CAT: protocolo autodetectado (código %u)\n", catCodec);
            } else {
                fuenteFrecuencia = FUENTE_MANUAL;
                Serial.println("CAT: sin equipo detectado; frecuencia en modo MANUAL");
            }
        }
        Serial.printf("CAT: %s a %d bps (CI-V 0x%02X). Frecuencia: %s\n",
                      catRadio.nombreCodec(), baudiosCAT, direccionCIV,
                      (fuenteFrecuencia == FUENTE_MANUAL) ? "manual" : "CAT");
        Serial.printf("PTT: modo=%u (0=AUTO 1=CAT 2=OPTO 3=AMBOS), QRP=%d\n",
                      (unsigned)pttModo, configRigQrp ? 1 : 0);

        // --- SC16IS752 del rotor ---
        if (sc16Rotor && sc16Rotor->begin(baudiosRotorPC)) {
            Serial.printf("SC16IS752 rotor canal A OK a %lu bps\n",
                          (unsigned long)baudiosRotorPC);
        } else {
            Serial.println("SC16IS752 rotor canal A ERROR");
        }

        // --- WiFi STA ---
        nvsLock();
        prefs.begin("master9300", true);
        String ssid = prefs.getString("ssid", "");
        String pass = prefs.getString("pass", "");
        prefs.end();
        nvsUnlock();

        WiFi.mode(WIFI_STA);
        WiFi.setSleep(false);
        WiFi.begin(ssid.c_str(), pass.c_str());
        unsigned long tW = millis();
        while (WiFi.status() != WL_CONNECTED && millis() - tW < TIEMPO_ESPERA_STA_MS) {
            digitalWrite(PIN_LED_AZUL, !digitalRead(PIN_LED_AZUL));
            delay(200);
        }
        if (WiFi.status() == WL_CONNECTED) {
            digitalWrite(PIN_LED_AZUL, HIGH);
            udp.begin(puertoActivo);
            Serial.printf("WiFi STA OK. IP: %s\n",
                          WiFi.localIP().toString().c_str());
        } else {
            Serial.println("WiFi STA falló. Relanzando portal cautivo.");
            iniciarPortalCautivo();
        }
        ultimoPaqueteRecibido = millis();
    }

    actualizarDatosEstacionDWIN();

    // --- Servidor web ---
    server.begin();
    Serial.printf("Servidor web/API activo en http://%s/\n",
                  (modoConfiguracionAP ? WiFi.softAPIP().toString()
                                       : WiFi.localIP().toString()).c_str());

    // --- Tareas FreeRTOS ---
    if (!modoConfiguracionAP) {
        xTaskCreatePinnedToCore(tareaComunicacionUDP, "UDP_HB",  6144, NULL, 4, NULL, 1);
        xTaskCreatePinnedToCore(tareaInterfazUsuario, "UI_DWIN", 4096, NULL, 3, NULL, 1);
        xTaskCreatePinnedToCore(tareaPerifericosSerie, "SER_CAT", 4096, NULL, 2, NULL, 0);
    }

    Serial.println("=== MAESTRO INICIADO ===");
}
// ============================================================================
// NVS, TRAMAS, PORTAL, API, TAREAS Y LOOP
// ============================================================================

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
    nvsLock();
    prefs.begin("master9300", true);
    size_t leido = prefs.getBytes("antenas", antenas, sizeof(antenas));
    antenaActiva = prefs.getUChar("ant_activa", 0);
    bandaActiva  = prefs.getUChar("bnd_activa", 7);
    prefs.end();
    nvsUnlock();
    if (antenaActiva >= MAX_ANTENAS) antenaActiva = 0;
    if (bandaActiva >= NUM_BANDAS_TOTALES) bandaActiva = 7;
    if (leido != sizeof(antenas)) { inicializarAntenasPorDefecto(); guardarAntenasNVS(); }
}

void guardarAntenasNVS() {
    nvsLock();
    prefs.begin("master9300", false);
    prefs.putBytes("antenas", antenas, sizeof(antenas));
    prefs.putUChar("ant_activa", antenaActiva);
    prefs.putUChar("bnd_activa", bandaActiva);
    prefs.end();
    nvsUnlock();
}

void aplicarAntenaActiva(uint8_t idAntena) {
    if (idAntena >= MAX_ANTENAS) return;
    estadoLock();
    antenaActiva = idAntena;
    if (antenas[idAntena].tipo == TIPO_ANTENA_ARO) modoAntenaActivo = MODO_ARO_HF;
    else if (antenas[idAntena].tipo == TIPO_ANTENA_YAGI) modoAntenaActivo = MODO_SATELITE_AZEL;
    else modoAntenaActivo = MODO_ARO_HF;
    estadoUnlock();
    guardarAntenasNVS();
}

void aplicarBandaActiva(uint8_t idxBanda) {
    if (idxBanda >= NUM_BANDAS_TOTALES) return;
    estadoLock();
    bandaActiva = idxBanda;
    bool compatible = bandaActivaEnAntena(antenaActiva, bandaActiva);
    if (!compatible) telemetriaA.flags_sistema |= FLAG_BANDA_NO_COMPATIBLE;
    else             telemetriaA.flags_sistema &= ~FLAG_BANDA_NO_COMPATIBLE;
    estadoUnlock();
    if (!compatible) Serial.printf("Banda %u no disponible en la antena %u\n",
                                   bandaActiva, antenaActiva);
    guardarAntenasNVS();
}

// ============================================================================
// NVS: RELÉS
// ============================================================================
void inicializarReleMapPorDefecto() {
    for (uint8_t i = 0; i < MAX_ANTENAS; i++) {
        releMapAntena[i] = (i < 8) ? (1 << i) : 0;
    }
}

void cargarReleMapNVS() {
    nvsLock();
    prefs.begin("master9300", true);
    size_t leido = prefs.getBytes("releMap", releMapAntena, sizeof(releMapAntena));
    prefs.end();
    nvsUnlock();
    if (leido != sizeof(releMapAntena)) { inicializarReleMapPorDefecto(); guardarReleMapNVS(); }
}

void guardarReleMapNVS() {
    nvsLock();
    prefs.begin("master9300", false);
    prefs.putBytes("releMap", releMapAntena, sizeof(releMapAntena));
    prefs.end();
    nvsUnlock();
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
    nvsLock();
    prefs.begin("master9300", true);
    size_t leido = prefs.getBytes("motorCfg", motorCfg, sizeof(motorCfg));
    prefs.end();
    nvsUnlock();
    if (leido != sizeof(motorCfg)) { inicializarMotorCfgPorDefecto(); guardarMotorCfgNVS(); }
}

void guardarMotorCfgNVS() {
    nvsLock();
    prefs.begin("master9300", false);
    prefs.putBytes("motorCfg", motorCfg, sizeof(motorCfg));
    prefs.end();
    nvsUnlock();
}

// ============================================================================
// NVS: ENCODERS
// ============================================================================
void inicializarEncoderCfgPorDefecto() {
    for (int i = 0; i < 8; i++) {
        encoderCfg[i].ppr        = PPR_ENCODER_DEFECTO;
        encoderCfg[i].ratioDisco = RATIO_DISCO_DEFECTO;
        encoderCfg[i].invertir   = 0;
        encoderCfg[i].filtro     = FILTRO_ENCODER_DEFECTO;
        encoderCfg[i].habilitado = 1;
    }
}

void cargarEncoderCfgNVS() {
    nvsLock();
    prefs.begin("master9300", true);
    size_t leido = prefs.getBytes("encoderCfg", encoderCfg, sizeof(encoderCfg));
    prefs.end();
    nvsUnlock();
    if (leido != sizeof(encoderCfg)) {
        inicializarEncoderCfgPorDefecto();
        guardarEncoderCfgNVS();
    }
}

void guardarEncoderCfgNVS() {
    nvsLock();
    prefs.begin("master9300", false);
    prefs.putBytes("encoderCfg", encoderCfg, sizeof(encoderCfg));
    prefs.end();
    nvsUnlock();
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
    nvsLock();
    prefs.begin("master9300", true);
    String ssid = prefs.getString("ssid", "");
    String pass = prefs.getString("pass", "");
    String escIp = prefs.getString("esc_ip", WIFI_IP_ESCLAVO_DEFECTO);
    escIp.toCharArray(esclavoIP_Str, sizeof(esclavoIP_Str));
    puertoActivo = prefs.getInt("port", PUERTO_UDP_DEFECTO);

    String aesHex = prefs.getString("aes", "");
    if (aesHex.length() == 64) hexStringToBytes(aesHex, claveAES, 32);
    else memcpy_P(claveAES, CLAVE_AES_DEFECTO, 32);
    hashClaveCRC32 = calcularCRC32(claveAES, 32);

    uint8_t  modo    = prefs.getUChar("modo", MODO_ARO_HF);
    uint8_t  rotor   = prefs.getUChar("rotor", ROTOR_AUTO);
    uint32_t rbaud   = prefs.getUInt("rbaud", 9600);
    float    azMax   = prefs.getFloat("az_max", AZIMUT_MAX_DEFECTO);
    float    elMax   = prefs.getFloat("el_max", ELEVACION_MAX_DEFECTO);
    int      catP    = prefs.getInt("cat", CAT_PROTOCOLO_DEFECTO);
    int      cbaud   = prefs.getInt("cbaud", CAT_BAUDIOS_DEFECTO);
    String   civStr  = prefs.getString("civ", String(CAT_DIR_CIV_DEFECTO, HEX));
    String   wUser   = prefs.getString("webuser", WEB_USER_DEFECTO);
    String   wPass   = prefs.getString("webpass", WEB_PASS_DEFECTO);
    uint8_t  ffuente = prefs.getUChar("ffuente", FUENTE_CAT);
    uint8_t  ptm     = prefs.getUChar("pttmode", PTT_MODO_AUTO);
    bool     qrp     = prefs.getBool("qrp", false);
    String   stationCall = prefs.getString("station_call", "");
    String   stationCountry = prefs.getString("station_country", "");
    uint8_t  stationIaru = prefs.getUChar("station_iaru", 0);
    String   stationLocator = prefs.getString("station_locator", "");
    bool     locatorAuto = prefs.getBool("locator_auto", false);
    prefs.end();
    nvsUnlock();

    (void)ssid; (void)pass;
    modoAntenaActivo     = (modo <= MODO_SATELITE_AZEL) ? modo : MODO_ARO_HF;
    protocoloRotorConfig = (rotor <= ROTOR_M2_ORION) ? rotor : ROTOR_AUTO;
    baudiosRotorPC       = (rbaud >= 1200 && rbaud <= 921600) ? rbaud : 9600;
    maxAzimutDeg         = (azMax >= 30.0f && azMax <= 360.0f) ? azMax : AZIMUT_MAX_DEFECTO;
    maxElevacionDeg      = (elMax >= 10.0f && elMax <= 180.0f) ? elMax : ELEVACION_MAX_DEFECTO;
    bool valido = (catP >= 0 && catP <= CAT_AUTO) ||
                  catP == CAT_KENWOOD_HH || catP == CAT_KENWOOD_LEGACY ||
                  catP == CAT_UVK5;
    catCodec     = valido ? (uint8_t)catP : CAT_CIV;
    baudiosCAT   = (cbaud >= 1200 && cbaud <= 921600) ? cbaud : CAT_BAUDIOS_DEFECTO;
    direccionCIV = (uint8_t)strtoul(civStr.c_str(), NULL, 16);
    if (direccionCIV == 0x00 || direccionCIV == 0xE0) direccionCIV = CAT_DIR_CIV_DEFECTO;

    webUser = (wUser.length() >= 1) ? wUser : String(WEB_USER_DEFECTO);
    webPass = (wPass.length() >= 8) ? wPass : String(WEB_PASS_DEFECTO);

    fuenteFrecuencia = (ffuente == FUENTE_MANUAL) ? FUENTE_MANUAL : FUENTE_CAT;
    pttModo          = (ptm <= PTT_MODO_AMBOS) ? ptm : PTT_MODO_AUTO;
    configRigQrp     = qrp;

    stationCall.toUpperCase();
    indicativoUsuario = stationCall.substring(0, VPW_TXT_INDICATIVO * 2);
    paisUsuario = stationCountry.substring(0, VPW_TXT_PAIS * 2);
    regionIARUUsuario = (stationIaru <= 3) ? stationIaru : 0;
    if (stationIaru > 3) {
        Serial.println("NVS: región IARU inválida; se descarta");
    }
    locatorUsuario = stationLocator.substring(0, VPW_TXT_LOCATOR * 2);
    if (locatorUsuario.length() > 0 &&
        !validarLocatorMaidenhead(locatorUsuario)) {
        Serial.println("NVS: locator Maidenhead inválido; se descarta");
        locatorUsuario = "";
    } else {
        locatorUsuario = normalizarLocatorMaidenhead(locatorUsuario);
    }
    locatorAutomaticoGPS = locatorAuto;

    ipEsclavo.fromString(esclavoIP_Str);
    if (ipEsclavo == IPAddress(0, 0, 0, 0)) ipEsclavo.fromString(WIFI_IP_ESCLAVO_DEFECTO);
}

void guardarConfiguracionNVS() {
    nvsLock();
    prefs.begin("master9300", false);
    prefs.putUChar("modo", modoAntenaActivo);
    prefs.putUChar("rotor", protocoloRotorConfig);
    prefs.putUInt("rbaud", baudiosRotorPC);
    prefs.putFloat("az_max", maxAzimutDeg);
    prefs.putFloat("el_max", maxElevacionDeg);
    prefs.putInt("cat", (int)catCodec);
    prefs.putInt("cbaud", baudiosCAT);
    prefs.putString("civ", String(direccionCIV, HEX));
    prefs.putUChar("ffuente", fuenteFrecuencia);
    prefs.putUChar("pttmode", pttModo);
    prefs.putBool("qrp", configRigQrp);
    prefs.end();
    nvsUnlock();
}

bool guardarDatosEstacionNVS() {
    nvsLock();
    if (!prefs.begin("master9300", false)) {
        nvsUnlock();
        Serial.println("NVS: no se pudo abrir la configuración de estación");
        return false;
    }
    bool ok = true;
    ok = prefs.putString("station_call", indicativoUsuario) > 0 && ok;
    ok = prefs.putString("station_country", paisUsuario) > 0 && ok;
    ok = prefs.putUChar("station_iaru", regionIARUUsuario) > 0 && ok;
    ok = prefs.putString("station_locator", locatorUsuario) > 0 && ok;
    ok = prefs.putBool("locator_auto", locatorAutomaticoGPS) > 0 && ok;
    prefs.end();
    nvsUnlock();
    if (!ok) Serial.println("NVS: error guardando la configuración de estación");
    return ok;
}

bool guardarModoLocatorNVS() {
    nvsLock();
    if (!prefs.begin("master9300", false)) {
        nvsUnlock();
        Serial.println("NVS: no se pudo abrir la configuración del locator");
        return false;
    }
    bool ok = prefs.putString("station_locator", locatorUsuario) > 0;
    ok = prefs.putBool("locator_auto", locatorAutomaticoGPS) > 0 && ok;
    prefs.end();
    nvsUnlock();
    if (!ok) Serial.println("NVS: error guardando el modo/locator GPS");
    return ok;
}

bool validarLocatorMaidenhead(const String& locator) {
    size_t len = locator.length();
    if (len == 0) return true;
    if (len > 10 || (len & 1U) != 0) return false;

    for (size_t i = 0; i < len; i++) {
        char c = (char)toupper((unsigned char)locator[i]);
        bool esLetra = ((i / 2U) & 1U) == 0;
        if (esLetra) {
            if (i < 2) {
                if (c < 'A' || c > 'R') return false;
            } else if (c < 'A' || c > 'X') {
                return false;
            }
        } else {
            if (c < '0' || c > '9') return false;
        }
    }
    return true;
}

String normalizarLocatorMaidenhead(const String& locator) {
    String resultado = locator;
    for (size_t i = 0; i < resultado.length(); i++) {
        char c = resultado[i];
        if (i < 4) c = (char)toupper((unsigned char)c);
        else        c = (char)tolower((unsigned char)c);
        resultado.setCharAt(i, c);
    }
    return resultado;
}

bool calcularLocatorMaidenhead(double latitud, double longitud, String& locator) {
    if (!isfinite(latitud) || !isfinite(longitud) ||
        latitud < -90.0 || latitud > 90.0 ||
        longitud < -180.0 || longitud > 180.0) {
        return false;
    }

    double lon = longitud + 180.0;
    double lat = latitud + 90.0;
    if (lon >= 360.0) lon = 359.999999;
    if (lat >= 180.0) lat = 179.999999;

    uint8_t campoLon = (uint8_t)(lon / 20.0);
    uint8_t campoLat = (uint8_t)(lat / 10.0);
    lon -= (double)campoLon * 20.0;
    lat -= (double)campoLat * 10.0;

    uint8_t cuadroLon = (uint8_t)(lon / 2.0);
    uint8_t cuadroLat = (uint8_t)(lat / 1.0);
    lon = (lon - (double)cuadroLon * 2.0) * 12.0;
    lat = (lat - (double)cuadroLat) * 24.0;

    uint8_t subcuadroLon = (uint8_t)lon;
    uint8_t subcuadroLat = (uint8_t)lat;
    if (subcuadroLon > 23) subcuadroLon = 23;
    if (subcuadroLat > 23) subcuadroLat = 23;

    char locatorCalc[7] = {
        (char)('A' + campoLon),
        (char)('A' + campoLat),
        (char)('0' + cuadroLon),
        (char)('0' + cuadroLat),
        (char)('a' + subcuadroLon),
        (char)('a' + subcuadroLat),
        '\0'
    };
    locator = locatorCalc;
    return true;
}

void actualizarDatosEstacionDWIN() {
    pantalla.escribirTextoVP(VP_TEXTO_INDICATIVO_ESTACION,
                             indicativoUsuario.c_str(),
                             VPW_TXT_INDICATIVO * 2);
    pantalla.escribirTextoVP(VP_TEXTO_PAIS_ESTACION, paisUsuario.c_str(),
                             VPW_TXT_PAIS * 2);
    pantalla.escribirVP16(VP_REGION_IARU, regionIARUUsuario);
    pantalla.escribirTextoVP(VP_TEXTO_LOCATOR_ESTACION, locatorUsuario.c_str(),
                             VPW_TXT_LOCATOR * 2);
    pantalla.escribirVP16(VP_LOCATOR_AUTO_GPS, locatorAutomaticoGPS ? 1 : 0);
    pantalla.escribirTextoVP(VP_ESTADO_CONFIG_ESTACION,
                             estadoConfigEstacion.c_str(),
                             VPW_TXT_CONFIG_ESTACION * 2);
}

void mostrarEstadoConfigEstacion(const char* texto) {
    estadoConfigEstacion = texto ? texto : "";
    pantalla.escribirTextoVP(VP_ESTADO_CONFIG_ESTACION,
                             estadoConfigEstacion.c_str(),
                             VPW_TXT_CONFIG_ESTACION * 2);
}

void iniciarEdicionEstacion(uint8_t campo) {
    campoEstacionEditando = campo;
    switch (campo) {
        case ESTACION_CAMPO_INDICATIVO:
            textoEdicionEstacion = indicativoUsuario;
            break;
        case ESTACION_CAMPO_PAIS:
            textoEdicionEstacion = paisUsuario;
            break;
        case ESTACION_CAMPO_REGION:
            textoEdicionEstacion = "";
            if (regionIARUUsuario > 0) textoEdicionEstacion = String(regionIARUUsuario);
            pantalla.escribirTextoVP(VP_TEXTO_TECLADO_NUMERICO,
                                     textoEdicionEstacion.c_str(),
                                     VPW_TXT_TECLADO_NUM * 2);
            pantalla.escribirVP16(VP_CAMPO_TECLADO_ACTIVO, campo);
            pantalla.cambiarPagina(DWIN_PAGINA_TECLADO_NUMERICO);
            return;
        case ESTACION_CAMPO_LOCATOR:
            textoEdicionEstacion = locatorUsuario;
            break;
        default:
            campoEstacionEditando = 0;
            return;
    }

    capaLetrasTeclado = 1;
    capaTecladoActual = 1;
    pantalla.escribirTextoVP(VP_TEXTO_TECLADO, textoEdicionEstacion.c_str(),
                             VPW_TXT_TECLADO * 2);
    pantalla.escribirVP16(VP_CAPA_TECLADO_TEXTO, capaTecladoActual);
    pantalla.escribirVP16(VP_CAMPO_TECLADO_ACTIVO, campoEstacionEditando);
    pantalla.cambiarPagina(DWIN_PAGINA_TECLADO_TEXTO);
}

void aceptarEdicionEstacion() {
    bool valido = true;
    switch (campoEstacionEditando) {
        case ESTACION_CAMPO_INDICATIVO:
            textoEdicionEstacion.toUpperCase();
            for (size_t i = 0; i < textoEdicionEstacion.length(); i++) {
                char c = textoEdicionEstacion[i];
                if (!isalnum((unsigned char)c) && c != '/') valido = false;
            }
            if (textoEdicionEstacion.length() > VPW_TXT_INDICATIVO * 2) {
                valido = false;
            }
            if (valido) indicativoUsuario = textoEdicionEstacion;
            break;

        case ESTACION_CAMPO_PAIS:
            for (size_t i = 0; i < textoEdicionEstacion.length(); i++) {
                unsigned char c = (unsigned char)textoEdicionEstacion[i];
                if (c < 0x20 || (c > 0x7E && c < 0xA0)) valido = false;
            }
            if (textoEdicionEstacion.length() > VPW_TXT_PAIS * 2) valido = false;
            if (valido) paisUsuario = textoEdicionEstacion;
            break;

        case ESTACION_CAMPO_LOCATOR:
            valido = validarLocatorMaidenhead(textoEdicionEstacion);
            if (valido) {
                locatorUsuario = normalizarLocatorMaidenhead(textoEdicionEstacion);
                locatorAutomaticoGPS = false;
                locatorCandidatoGPS = "";
            }
            break;

        default:
            valido = false;
            break;
    }

    if (!valido) {
        Serial.println("DWIN: campo de estación inválido; revise el valor");
        mostrarEstadoConfigEstacion("Valor no valido");
        return;
    }

    campoEstacionEditando = 0;
    pantalla.cambiarPagina(DWIN_PAGINA_CONFIG_ESTACION);
    actualizarDatosEstacionDWIN();
    mostrarEstadoConfigEstacion("Edicion aceptada; pulse GUARDAR");
}

void procesarTecladoTexto(uint16_t valor) {
    if (campoEstacionEditando == 0 ||
        campoEstacionEditando == ESTACION_CAMPO_REGION) return;

    if (valor == DWIN_TECLA_CANCELAR) {
        campoEstacionEditando = 0;
        pantalla.cambiarPagina(DWIN_PAGINA_CONFIG_ESTACION);
        actualizarDatosEstacionDWIN();
        return;
    }
    if (valor == DWIN_TECLA_ACEPTAR) {
        aceptarEdicionEstacion();
        return;
    }
    if (valor == DWIN_TECLA_RETROCESO) {
        if (textoEdicionEstacion.length() > 0) {
            textoEdicionEstacion.remove(textoEdicionEstacion.length() - 1);
        }
    } else if (valor == DWIN_TECLA_LIMPIAR) {
        textoEdicionEstacion = "";
    } else if (valor == DWIN_TECLA_MAYUSCULAS) {
        capaLetrasTeclado = capaLetrasTeclado ? 0 : 1;
        capaTecladoActual = capaLetrasTeclado;
        pantalla.escribirVP16(VP_CAPA_TECLADO_TEXTO, capaTecladoActual);
    } else if (valor == DWIN_TECLA_SIMBOLOS) {
        capaTecladoActual = 2;
        pantalla.escribirVP16(VP_CAPA_TECLADO_TEXTO, capaTecladoActual);
    } else if (valor == DWIN_TECLA_LETRAS) {
        capaTecladoActual = capaLetrasTeclado;
        pantalla.escribirVP16(VP_CAPA_TECLADO_TEXTO, capaTecladoActual);
    } else {
        char c = 0;
        if (valor == ' ') c = ' ';
        else if (valor >= 0x21 && valor <= 0x7E) c = (char)valor;
        else if (campoEstacionEditando == ESTACION_CAMPO_PAIS &&
                 valor >= 0xA0 && valor <= 0xFF) c = (char)valor;
        if (c != 0) {
            uint8_t maxLen = (campoEstacionEditando == ESTACION_CAMPO_INDICATIVO)
                           ? VPW_TXT_INDICATIVO * 2
                           : (campoEstacionEditando == ESTACION_CAMPO_PAIS)
                           ? VPW_TXT_PAIS * 2
                           : VPW_TXT_LOCATOR * 2;
            if (textoEdicionEstacion.length() < maxLen) {
                if (campoEstacionEditando == ESTACION_CAMPO_INDICATIVO) {
                    c = (char)toupper((unsigned char)c);
                }
                textoEdicionEstacion += c;
            }
        }
    }

    pantalla.escribirTextoVP(VP_TEXTO_TECLADO, textoEdicionEstacion.c_str(),
                             VPW_TXT_TECLADO * 2);
}

void procesarTecladoNumerico(uint16_t valor) {
    if (campoEstacionEditando != ESTACION_CAMPO_REGION) return;

    if (valor == DWIN_TECLA_CANCELAR) {
        campoEstacionEditando = 0;
        pantalla.cambiarPagina(DWIN_PAGINA_CONFIG_ESTACION);
        actualizarDatosEstacionDWIN();
        return;
    }
    if (valor == DWIN_TECLA_RETROCESO) {
        if (textoEdicionEstacion.length() > 0) {
            textoEdicionEstacion.remove(textoEdicionEstacion.length() - 1);
        }
    } else if (valor == DWIN_TECLA_LIMPIAR) {
        textoEdicionEstacion = "";
    } else if (valor == DWIN_TECLA_ACEPTAR) {
        if (textoEdicionEstacion.length() != 1 ||
            textoEdicionEstacion[0] < '1' || textoEdicionEstacion[0] > '3') {
            Serial.println("DWIN: la región IARU debe ser 1, 2 o 3");
            mostrarEstadoConfigEstacion("Region IARU: use 1, 2 o 3");
            return;
        }
        regionIARUUsuario = (uint8_t)(textoEdicionEstacion[0] - '0');
        campoEstacionEditando = 0;
        pantalla.cambiarPagina(DWIN_PAGINA_CONFIG_ESTACION);
        actualizarDatosEstacionDWIN();
        mostrarEstadoConfigEstacion("Edicion aceptada; pulse GUARDAR");
        return;
    } else if (valor >= '0' && valor <= '9') {
        textoEdicionEstacion = "";
        textoEdicionEstacion += (char)valor;
    }

    pantalla.escribirTextoVP(VP_TEXTO_TECLADO_NUMERICO,
                             textoEdicionEstacion.c_str(),
                             VPW_TXT_TECLADO_NUM * 2);
}

void actualizarLocatorAutomatico(const PayloadTramaB& gps) {
    if (!locatorAutomaticoGPS || !gps.gps_fix_valido) {
        locatorCandidatoGPS = "";
        return;
    }

    String candidato;
    if (!calcularLocatorMaidenhead(gps.latitud, gps.longitud, candidato)) {
        Serial.println("GPS: coordenadas inválidas para calcular locator");
        return;
    }
    if (candidato == locatorUsuario) {
        locatorCandidatoGPS = "";
        return;
    }
    if (candidato != locatorCandidatoGPS) {
        locatorCandidatoGPS = candidato;
        inicioCandidatoLocatorMs = millis();
        return;
    }
    if (millis() - inicioCandidatoLocatorMs < 5000UL) return;

    locatorUsuario = candidato;
    locatorCandidatoGPS = "";
    actualizarDatosEstacionDWIN();
    Serial.printf("GPS: locator Maidenhead actualizado a %s\n",
                  locatorUsuario.c_str());
    if (!guardarModoLocatorNVS()) {
        mostrarEstadoConfigEstacion("Error guardando locator GPS");
    } else {
        mostrarEstadoConfigEstacion("Locator actualizado por GPS");
    }
}

void cargarWindConfigNVS() {
    nvsLock();
    prefs.begin("master9300", true);
    windLimiteParkingKmh    = prefs.getFloat("wind_park", WIND_DEFAULT_PARKING_KMH);
    windLimiteDesparkingKmh = prefs.getFloat("wind_desc", WIND_DEFAULT_DESPARKING_KMH);
    windToleranciaDeg       = prefs.getFloat("wind_tol",  WIND_DEFAULT_TOLERANCIA_DEG);
    prefs.end();
    nvsUnlock();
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
    nvsLock();
    prefs.begin("master9300", false);
    prefs.putFloat("wind_park", windLimiteParkingKmh);
    prefs.putFloat("wind_desc", windLimiteDesparkingKmh);
    prefs.putFloat("wind_tol",  windToleranciaDeg);
    prefs.end();
    nvsUnlock();
}

// ============================================================================
// PROCESAMIENTO DE TRAMAS RECIBIDAS DEL ESCLAVO
// ============================================================================
void procesarTramaRecibida(const uint8_t* decOut, size_t payloadLen) {
    if (payloadLen == 0) return;
    uint8_t idTrama = decOut[0];

    if (idTrama == TRAMA_SISTEMA_A && payloadLen == sizeof(PayloadTramaA)) {
        uint8_t estadoMotor;
        estadoLock();
        memcpy(&telemetriaA, decOut, sizeof(PayloadTramaA));
        estadoMotor   = telemetriaA.estado_motor;

        // --- v1.0.17: extraer viento y parking a variables globales ---
        windSpeedKmh  = telemetriaA.wind_speed_kmh_x10 / 10.0f;
        windDirDeg    = telemetriaA.wind_dir_deg_x10   / 10.0f;
        windBearing   = telemetriaA.wind_bearing;
        windValid     = telemetriaA.wind_valid != 0;
        parkingState  = telemetriaA.parking_state;
        parkingMotivo = telemetriaA.parking_motivo;
        heatOn        = telemetriaA.heat_on != 0;
        windCaotico   = (telemetriaA.flags_sistema & FLAG_WIND_CAOTICO) != 0;
        windRafaga    = (telemetriaA.flags_sistema & FLAG_WIND_RAFAGA)  != 0;
        windSensorError = (telemetriaA.flags_sistema & FLAG_WIND_SENSOR_ERROR) != 0;

        // --- v1.0.18: extraer perfil de calibración activo ---
        perfilActivo  = telemetriaA.perfilActivo & 0x07;   // 0..4
        estadoUnlock();

        if (estadoMotor == MOTOR_AUTOTUNE) {
            autotuneVistoOcupado = true;
        } else if (estadoMotor == MOTOR_IDLE && autotuneActivoAhora() &&
                   autotuneVistoOcupado) {
            solicitarAutotune(AT_SOL_FINALIZAR_OK);
        }
    } else if (idTrama == TRAMA_GPS_B && payloadLen == sizeof(PayloadTramaB)) {
        estadoLock();
        memcpy(&telemetriaB, decOut, sizeof(PayloadTramaB));   // 24 B en v1.0.18
        estadoUnlock();
    } else if (idTrama == TRAMA_CALIBRACION && payloadLen == sizeof(PayloadCalibracion)) {
        PayloadCalibracion cal;
        memcpy(&cal, decOut, sizeof(cal));
        Serial.printf("Calibración recibida: banda=%u punto=%u C1=%lld C2=%lld\n",
                      cal.banda, cal.punto, (long long)cal.pulsoC1, (long long)cal.pulsoC2);
    } else if (idTrama == TRAMA_RELE_MAP && payloadLen == sizeof(PayloadReleMap)) {
        PayloadReleMap rm;
        memcpy(&rm, decOut, sizeof(rm));
        estadoLock();
        memcpy(releMapAntena, rm.releMap, MAX_ANTENAS);
        estadoUnlock();
        guardarReleMapNVS();
    } else if (idTrama == TRAMA_CONFIG_ACK && payloadLen == sizeof(PayloadConfigAck)) {
        PayloadConfigAck ack;
        memcpy(&ack, decOut, sizeof(ack));
        Serial.printf("ACK: comando=0x%02X estado=%u detalle=%u\n",
                      ack.comando, ack.estado, ack.detalle);
    } else if (idTrama == TRAMA_MOTOR_CONFIG && payloadLen == sizeof(PayloadMotorConfigCompleta)) {
        PayloadMotorConfigCompleta mc;
        memcpy(&mc, decOut, sizeof(mc));
        estadoLock();
        for (int i = 0; i < 4; i++) motorCfg[i] = mc.motores[i];
        estadoUnlock();
        guardarMotorCfgNVS();
    } else if (idTrama == TRAMA_ENCODER_CONFIG && payloadLen == sizeof(PayloadEncoderConfigCompleta)) {
        PayloadEncoderConfigCompleta ec;
        memcpy(&ec, decOut, sizeof(ec));
        estadoLock();
        for (int i = 0; i < 8; i++) encoderCfg[i] = ec.encoders[i];
        estadoUnlock();
        guardarEncoderCfgNVS();
    } else if (idTrama == TRAMA_WIND_STATUS && payloadLen == sizeof(PayloadWindStatus)) {
        PayloadWindStatus ws;
        memcpy(&ws, decOut, sizeof(ws));
        estadoLock();
        windSpeedKmh  = ws.wind_speed_kmh_x10 / 10.0f;
        windDirDeg    = ws.wind_dir_deg_x10   / 10.0f;
        windBearing   = ws.wind_bearing;
        windValid     = ws.wind_valid != 0;
        parkingState  = ws.parking_state;
        parkingMotivo = ws.parking_motivo;
        estadoUnlock();
    }
}
// ============================================================================
// ENVÍO DE CONFIGURACIÓN AL ESCLAVO
// ============================================================================
void enviarRedAlEsclavo() {
    nvsLock();
    prefs.begin("master9300", true);
    String ssid = prefs.getString("ssid", "");
    String pass = prefs.getString("pass", "");
    prefs.end();
    nvsUnlock();

    if (ssid.length() > 32) ssid = ssid.substring(0, 32);
    if (pass.length() > 63) pass = pass.substring(0, 63);

    for (int offset = 0; offset < 32; offset += 8) {
        uint64_t chars = 0;
        for (int i = 0; i < 8; i++) {
            char c = (offset + i < (int)ssid.length()) ? ssid[offset + i] : 0;
            chars |= ((uint64_t)(uint8_t)c) << (i * 8);
        }
        enviarComandoUDP(CMD_SET_CONFIG_RED, CFG_RED_SSID, (int64_t)chars, 0.0f, 0.0f, offset);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    for (int offset = 0; offset < 64; offset += 8) {
        uint64_t chars = 0;
        for (int i = 0; i < 8; i++) {
            char c = (offset + i < (int)pass.length()) ? pass[offset + i] : 0;
            chars |= ((uint64_t)(uint8_t)c) << (i * 8);
        }
        enviarComandoUDP(CMD_SET_CONFIG_RED, CFG_RED_PASS, (int64_t)chars, 0.0f, 0.0f, offset);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    Serial.printf("Red enviada al Esclavo (SSID %u, PASS %u)\n",
                  (unsigned)ssid.length(), (unsigned)pass.length());
}

void enviarClaveAESAlEsclavo() {
    for (int offset = 0; offset < 32; offset += 8) {
        uint64_t chars = 0;
        for (int i = 0; i < 8; i++) chars |= ((uint64_t)claveAES[offset + i]) << (i * 8);
        enviarComandoUDP(CMD_SET_CLAVE_AES, 0, (int64_t)chars, 0.0f, 0.0f, offset);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    Serial.println("Clave AES enviada al Esclavo");
}

void enviarAntenasAlEsclavo() {
    Antena copia[MAX_ANTENAS];
    estadoLock();
    memcpy(copia, antenas, sizeof(copia));
    estadoUnlock();

    for (uint8_t i = 0; i < MAX_ANTENAS; i++) {
        for (int offset = 0; offset < 32; offset += 8) {
            uint64_t chars = 0;
            for (int j = 0; j < 8; j++) {
                char c = (offset + j < (int)strlen(copia[i].nombreCustom)) ?
                         copia[i].nombreCustom[offset + j] : 0;
                chars |= ((uint64_t)(uint8_t)c) << (j * 8);
            }
            enviarComandoUDP(CMD_SET_NOMBRE_ANTENA, i, (int64_t)chars, 0.0f, 0.0f, offset);
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        enviarComandoUDP(CMD_SET_MOTORES_ANTENA, i, copia[i].motores);
        vTaskDelay(pdMS_TO_TICKS(20));
        for (uint8_t b = 0; b < NUM_BANDAS_TOTALES; b++) {
            bool activa = (copia[i].bandasActivas & (1UL << b)) != 0;
            enviarComandoUDP(CMD_SET_BANDA_ANTENA, i, b, 0.0f, 0.0f, activa ? 1 : 0);
            vTaskDelay(pdMS_TO_TICKS(20));
        }
    }
    Serial.println("Antenas enviadas al Esclavo");
}

void enviarReleMapAlEsclavo() {
    uint8_t copia[MAX_ANTENAS];
    estadoLock();
    memcpy(copia, releMapAntena, sizeof(copia));
    estadoUnlock();
    for (uint8_t i = 0; i < MAX_ANTENAS; i++) {
        enviarComandoUDP(CMD_SET_RELE_MAP, i, 0, 0.0f, 0.0f, copia[i]);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    Serial.println("Mapa de relés enviado al Esclavo");
}

void enviarMotoresAlEsclavo() {
    MotorConfig copia[4];
    estadoLock();
    memcpy(copia, motorCfg, sizeof(copia));
    estadoUnlock();
    for (uint8_t i = 0; i < 4; i++) {
        enviarComandoUDP(CMD_SET_MOTOR_CONFIG, i + 1, copia[i].ratio, 0.0f, 0.0f, 0);
        enviarComandoUDP(CMD_SET_MOTOR_CONFIG, i + 1, copia[i].micropasos, 0.0f, 0.0f, 1);
        enviarComandoUDP(CMD_SET_MOTOR_CONFIG, i + 1, copia[i].pasosPorVueltaMotor, 0.0f, 0.0f, 2);
        enviarComandoUDP(CMD_SET_MOTOR_CONFIG, i + 1, copia[i].backlash, 0.0f, 0.0f, 3);
        enviarComandoUDP(CMD_SET_MOTOR_CONFIG, i + 1, copia[i].velocidadMin, 0.0f, 0.0f, 4);
        enviarComandoUDP(CMD_SET_MOTOR_CONFIG, i + 1, copia[i].velocidadMax, 0.0f, 0.0f, 5);
        enviarComandoUDP(CMD_SET_MOTOR_CONFIG, i + 1, 0, copia[i].corrienteTB6600, 0.0f, 6);
        enviarComandoUDP(CMD_SET_MOTOR_CONFIG, i + 1, copia[i].invertirDireccion, 0.0f, 0.0f, 7);
        enviarComandoUDP(CMD_SET_MOTOR_CONFIG, i + 1, copia[i].habilitado, 0.0f, 0.0f, 8);
        vTaskDelay(pdMS_TO_TICKS(30));
    }
    Serial.println("Motores enviados al Esclavo");
}

void enviarEncodersAlEsclavo() {
    EncoderConfig copia[8];
    estadoLock();
    memcpy(copia, encoderCfg, sizeof(copia));
    estadoUnlock();
    for (uint8_t i = 0; i < 8; i++) {
        enviarComandoUDP(CMD_SET_ENCODER_CONFIG, i, copia[i].ppr, 0.0f, 0.0f, 0);
        enviarComandoUDP(CMD_SET_ENCODER_CONFIG, i, 0, copia[i].ratioDisco, 0.0f, 1);
        enviarComandoUDP(CMD_SET_ENCODER_CONFIG, i, copia[i].invertir, 0.0f, 0.0f, 2);
        enviarComandoUDP(CMD_SET_ENCODER_CONFIG, i, copia[i].filtro, 0.0f, 0.0f, 3);
        enviarComandoUDP(CMD_SET_ENCODER_CONFIG, i, copia[i].habilitado, 0.0f, 0.0f, 4);
        vTaskDelay(pdMS_TO_TICKS(30));
    }
    Serial.println("Encoders enviados al Esclavo");
}

void enviarWindConfigAlEsclavo() {
    enviarComandoUDP(CMD_SET_WIND_LIMIT,
                     (int64_t)windLimiteParkingKmh,
                     (int64_t)windLimiteDesparkingKmh);
    vTaskDelay(pdMS_TO_TICKS(50));
    enviarComandoUDP(CMD_SET_WIND_TOLERANCIA, (int64_t)windToleranciaDeg);
    vTaskDelay(pdMS_TO_TICKS(50));
    Serial.printf("Viento enviado al Esclavo: parking=%.0f km/h, desparking=%.0f km/h, tol=%.0f°\n",
                  (double)windLimiteParkingKmh,
                  (double)windLimiteDesparkingKmh,
                  (double)windToleranciaDeg);
}

void enviarConfigAlEsclavo() {
    Serial.println("Enviando configuración completa al Esclavo...");
    enviarRedAlEsclavo();
    vTaskDelay(pdMS_TO_TICKS(200));
    enviarClaveAESAlEsclavo();
    vTaskDelay(pdMS_TO_TICKS(200));
    enviarAntenasAlEsclavo();
    vTaskDelay(pdMS_TO_TICKS(500));
    enviarReleMapAlEsclavo();
    vTaskDelay(pdMS_TO_TICKS(200));
    enviarMotoresAlEsclavo();
    vTaskDelay(pdMS_TO_TICKS(300));
    enviarEncodersAlEsclavo();
    vTaskDelay(pdMS_TO_TICKS(200));
    enviarWindConfigAlEsclavo();
    Serial.println("Configuración completa enviada");
}
// ============================================================================
// PORTAL CAUTIVO (HTML)
// ============================================================================
const char HTML_HEAD[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html lang='es'><head><meta charset='UTF-8'>
<meta name='viewport' content='width=device-width,initial-scale=1'>
<title>CONTROLLER 9300 ARO/SAT v1.0.18</title>
<style>
body{font-family:sans-serif;background:#121212;color:#eee;padding:15px}
.box{max-width:680px;margin:auto;background:#1e1e1e;padding:20px;border-radius:8px}
h2{color:#00bcd4;text-align:center}
h3{color:#ff9800;margin-top:20px;border-bottom:1px solid #444;padding-bottom:4px}
label{display:block;margin-top:8px;font-size:13px}
input,select{width:100%;padding:8px;margin-top:4px;background:#2c2c2c;color:#fff;border:1px solid #444;border-radius:4px;box-sizing:border-box}
button{width:100%;padding:12px;margin-top:20px;background:#00bcd4;color:#000;font-weight:bold;border:none;border-radius:4px;cursor:pointer}
button.alt{background:#ff9800}
button.warn{background:#f44336;color:#fff}
table{width:100%;border-collapse:collapse;margin-top:10px;font-size:12px}
th,td{border:1px solid #444;padding:4px;text-align:center}
th{background:#333}
.badge{padding:2px 6px;border-radius:3px;font-size:11px}
.ok{background:#4caf50;color:#fff}
.warn{background:#ff9800;color:#000}
.err{background:#f44336;color:#fff}
</style></head><body><div class='box'>
<h2>CONTROLLER 9300 ARO/SAT v1.0.18</h2>
)rawliteral";

const char HTML_FORM_MAIN[] PROGMEM = R"rawliteral(
<form action='/save' method='POST'>
<h3>Red WiFi</h3>
<label>SSID</label><input name='ssid' required>
<label>Password</label><input type='password' name='pass' required>
<label>IP del Esclavo</label><input name='esc_ip' value='192.168.0.5' required>
<label>Puerto UDP</label><input type='number' name='port' value='12345' required>
<label>Clave AES-256 (64 Hex)</label>
<input name='aes' value='6bd88dfc43e9678b0148f57cfbdf13ea5b55dad61e25808de476ed97bc58e6b6' minlength='64' maxlength='64' required>

<h3>Operación</h3>
<label>Modo de Antena</label>
<select name='modo'><option value='0'>Aro Magnético (HF)</option><option value='1'>Satélite Az/El (VHF/UHF)</option></select>
<label>Protocolo Rotor PC</label>
<select name='rotor'><option value='0'>Auto-Detección</option><option value='1'>EasyComm II</option><option value='2'>Yaesu GS-232B</option><option value='3'>Hy-Gain DCU-1</option><option value='4'>M2 Orion</option></select>
<label>Baudios Rotor PC</label>
<select name='rbaud'><option value='4800'>4800</option><option value='9600' selected>9600</option><option value='19200'>19200</option><option value='115200'>115200</option></select>

<h3>CAT</h3>
<label>Protocolo CAT</label>
<select name='cat'><option value='0'>Icom CI-V</option><option value='1'>Kenwood / Elecraft / QDX / Ten-Tec (ASCII)</option><option value='2'>Yaesu moderno ASCII (FT-891/991/FTdx)</option><option value='3'>Yaesu clásico 5 bytes (FT-817/857/897)</option><option value='6'>Kenwood legacy TS-850/450/690 (8N2, sin potencia)</option><option value='5'>Kenwood portátil TH-F6/F7 (FQ/TX)</option><option value='7'>Quansheng UV-K5 con firmware F4HWN (CAT)</option><option value='4'>Auto</option></select>
<label>Baudios CAT</label><input type='number' name='cbaud' value='19200'>
<label>Dirección CI-V (Hex)</label><input name='civ' value='94' maxlength='2'>
<label>Origen de la frecuencia</label>
<select name='ffuente'><option value='0'>CAT (leer del equipo)</option><option value='1'>Manual (teclado / API)</option></select>

<h3>PTT y Autotune</h3>
<label>Modo de PTT</label>
<select name='pttmode'>
  <option value='0'>AUTO</option>
  <option value='1'>Solo CAT</option>
  <option value='2'>Solo OPTO</option>
  <option value='3'>AMBOS</option>
</select>
<label><input type='checkbox' name='qrp' value='1'> Mi equipo es QRP (&lt;= 12 W)</label>

<h3>Viento y Parking</h3>
<label>Umbral de parking (km/h)</label><input type='number' name='wind_park' value='60' min='10' max='150' step='1'>
<label>Umbral de desparking (km/h)</label><input type='number' name='wind_desc' value='30' min='5' max='145' step='1'>
<label>Tolerancia de seguimiento (°)</label><input type='number' name='wind_tol' value='15' min='5' max='45' step='1'>
<label><input type='checkbox' name='heat' value='1'> Encender calefactor del sensor de viento</label>

<h3>API / Seguridad</h3>
<label>Usuario API (HTTP Basic)</label>
<input name='webuser' value='' placeholder='dejar vacío para no cambiar'>
<label>Clave API (mín. 8)</label>
<input type='password' name='webpass' value='' placeholder='dejar vacío para no cambiar'>

<button type='submit'>Guardar y Reiniciar</button>
</form>
<form action='/enviar_config' method='POST'>
<button type='submit' class='alt'>Enviar configuración al Esclavo</button>
</form>
)rawliteral";

const char HTML_FORM_PARKING[] PROGMEM = R"rawliteral(
<h3>Control de Parking</h3>
<form action='/api/parking' method='POST'>
<button type='submit' name='accion' value='toggle' class='warn'>Forzar / Desforzar Parking</button>
</form>
)rawliteral";

const char HTML_FORM_FREC[] PROGMEM = R"rawliteral(
<h3>Frecuencia manual</h3>
<form action='/frecuencia' method='POST'>
<label>Frecuencia (14070000 Hz, 14.070 MHz o 3573k)</label>
<input name='hz' placeholder='14.070' required>
<button type='submit' class='alt'>Aplicar frecuencia</button>
</form>
<p style='font-size:12px'>Para equipos sin CAT: teclea la frecuencia y el
controlador ajusta banda, antena y aro. Pon el origen en "Manual" para que el
CAT no la sobrescriba.</p>
)rawliteral";

const char HTML_TAIL[] PROGMEM = R"rawliteral(
</div></body></html>
)rawliteral";

// ============================================================================
// HELPERS DE PARSING Y AUTENTICACIÓN
// ============================================================================
static bool parsearFrecuenciaTexto(String s, uint64_t& hz) {
    s.trim();
    if (s.length() == 0) return false;
    s.replace(",", ".");

    bool forzarMHz = false, forzarKHz = false;
    char ultimo = s.charAt(s.length() - 1);
    if (ultimo == 'k' || ultimo == 'K') { forzarKHz = true; s = s.substring(0, s.length() - 1); }
    else if (ultimo == 'm' || ultimo == 'M') { forzarMHz = true; s = s.substring(0, s.length() - 1); }
    s.trim();
    if (s.length() == 0 || s.length() > 12) return false;

    for (unsigned int i = 0; i < s.length(); i++) {
        char c = s.charAt(i);
        if (!isdigit((unsigned char)c) && c != '.') return false;
    }
    bool tienePunto = (s.indexOf('.') >= 0);
    if (tienePunto && s.indexOf('.') != s.lastIndexOf('.')) return false;

    double v = s.toDouble();
    if (v <= 0.0) return false;

    double hzD;
    if (forzarMHz || tienePunto)   hzD = v * 1000000.0;
    else if (forzarKHz)            hzD = v * 1000.0;
    else if (s.length() <= 3)      hzD = v * 1000000.0;
    else if (s.length() <= 5)      hzD = v * 1000.0;
    else                           hzD = v;

    if (hzD < (double)CAT_FREQ_MIN_HZ || hzD > (double)CAT_FREQ_MAX_HZ) return false;
    hz = (uint64_t)(hzD + 0.5);
    return true;
}

static bool autorizado() {
    if (server.authenticate(webUser.c_str(), webPass.c_str())) return true;
    server.requestAuthentication(BASIC_AUTH, "CONTROLLER 9300",
                                 "Acceso restringido");
    return false;
}

// ============================================================================
// REGISTRO DE RUTAS WEB
// ============================================================================
void registrarRutasWeb() {
    // --- Página principal ---
    server.on("/", []() {
        estadoLock();
        String html = FPSTR(HTML_HEAD);
        html += "<p>Estado: <span class='badge ";
        if (telemetriaA.flags_sistema & FLAG_MODO_DEGRADADO) html += "warn'>DEGRADADO";
        else if (errorComunicacion) html += "err'>SIN ENLACE";
        else html += "ok'>OK";
        html += "</span>";
        if (telemetriaA.flags_sistema & FLAG_PARKING_ACTIVO) {
            html += " &nbsp; <span class='badge warn'>PARKING</span>";
        }
        if (telemetriaA.flags_sistema & FLAG_WIND_ALTA) {
            html += " &nbsp; <span class='badge err'>VIENTO ALTO</span>";
        }
        html += "</p>";
        html += "<p>Frecuencia: <b>";
        html += String((double)frecuenciaCAT / 1000000.0, 4);
        html += " MHz</b> &nbsp; Origen: ";
        html += (fuenteFrecuencia == FUENTE_MANUAL) ? "manual" : "CAT";
        html += " &nbsp; Equipo: ";
        html += catRadio.nombreCodec();
        html += " &nbsp; Perfil: ";
        html += String((unsigned)(perfilActivo + 1));
        html += "</p>";
        html += "<p>Viento: <b>";
        html += String(windValid ? windSpeedKmh : 0.0f, 1);
        html += " km/h</b> &nbsp; Dir: ";
        html += String(windValid ? windDirDeg : 0.0f, 1);
        html += "° &nbsp; Parking: ";
        switch (parkingState) {
            case 0: html += "IDLE"; break;
            case 1: html += "ACTIVO"; break;
            case 2: html += "FORZADO"; break;
        }
        if (parkingMotivo == 1) html += " (viento)";
        else if (parkingMotivo == 2) html += " (enlace)";
        else if (parkingMotivo == 3) html += " (operador)";
        html += " &nbsp; Calefactor: ";
        html += heatOn ? "ON" : "OFF";
        html += "</p>";
        estadoUnlock();

        html += FPSTR(HTML_FORM_MAIN);
        html += FPSTR(HTML_FORM_PARKING);

        // Tabla de antenas
        html += "<h3>Antenas</h3><table><tr><th>ID</th><th>Nombre</th><th>Tipo</th><th>Motores</th><th>Bandas</th><th>Relés</th></tr>";
        for (uint8_t i = 0; i < MAX_ANTENAS; i++) {
            html += "<tr><td>" + String(i) + "</td><td>";
            html += antenas[i].fija ? String(nombreAntena(i)) : String(antenas[i].nombreCustom);
            html += "</td><td>";
            switch (antenas[i].tipo) {
                case TIPO_ANTENA_ARO: html += "Aro"; break;
                case TIPO_ANTENA_DIPOLO: html += "Dipolo"; break;
                case TIPO_ANTENA_YAGI: html += "Yagi"; break;
                case TIPO_ANTENA_VERTICAL: html += "Vertical"; break;
                default: html += "Otra"; break;
            }
            html += "</td><td>";
            if (antenas[i].motores & MOTOR_C1) html += "C1 ";
            if (antenas[i].motores & MOTOR_C2) html += "C2 ";
            if (antenas[i].motores & MOTOR_M3) html += "M3 ";
            if (antenas[i].motores & MOTOR_M4) html += "M4 ";
            html += "</td><td>";
            for (uint8_t b = 0; b < NUM_BANDAS_TOTALES; b++) {
                if (bandaActivaEnAntena(i, b)) { html += BANDAS_TODAS[b].nombre; html += " "; }
            }
            html += "</td><td>0x";
            html += String(releMapAntena[i], HEX);
            html += "</td></tr>";
        }
        html += "</table>";
        html += FPSTR(HTML_FORM_FREC);
        html += FPSTR(HTML_TAIL);
        server.send(200, "text/html", html);
    });

    // --- Guardar configuración general ---
    server.on("/save", HTTP_POST, []() {
        if (sistemaConfigurado && !autorizado()) return;

        String ssid   = server.arg("ssid");
        String pass   = server.arg("pass");
        String escIp  = server.arg("esc_ip");
        String aesHex = server.arg("aes");
        long   port   = server.arg("port").toInt();
        String wUser  = server.arg("webuser");
        String wPass  = server.arg("webpass");
        if (wUser.length() == 0) wUser = webUser;
        if (wPass.length() == 0) wPass = webPass;

        bool ok = (ssid.length() > 0 && ssid.length() <= 32 &&
                   pass.length() >= 8 && pass.length() <= 63 &&
                   port >= 1 && port <= 65535 &&
                   (aesHex.length() == 0 || aesHex.length() == 64) &&
                   wUser.length() >= 1 && wUser.length() <= 32 &&
                   wPass.length() >= 8 && wPass.length() <= 63);
        IPAddress prueba;
        if (ok && !prueba.fromString(escIp)) ok = false;
        if (!ok) {
            server.send(400, "text/html",
                        "<h3>Datos inválidos</h3><p>Comprueba SSID, password, IP, puerto, clave AES y credenciales.</p>");
            return;
        }

        // Validar umbrales de viento
        float limP = server.arg("wind_park").toFloat();
        float limD = server.arg("wind_desc").toFloat();
        float tol  = server.arg("wind_tol").toFloat();
        if (limP < WIND_MIN_PARKING_KMH || limP > WIND_MAX_PARKING_KMH ||
            limD < WIND_MIN_DESPARKING_KMH || limD >= limP - 5.0f ||
            tol < WIND_MIN_TOLERANCIA_DEG || tol > WIND_MAX_TOLERANCIA_DEG) {
            server.send(400, "text/html",
                        "<h3>Umbrales de viento inválidos</h3>"
                        "<p>Parking 10-150, desparking 5-(parking-5), tolerancia 5-45.</p>");
            return;
        }

        nvsLock();
        prefs.begin("master9300", false);
        prefs.putString("ssid", ssid);
        prefs.putString("pass", pass);
        prefs.putString("esc_ip", escIp);
        prefs.putInt("port", (int)port);
        if (aesHex.length() == 64) prefs.putString("aes", aesHex);
        prefs.putString("webuser", wUser);
        prefs.putString("webpass", wPass);
        prefs.putUChar("modo", (uint8_t)server.arg("modo").toInt());
        prefs.putUChar("rotor", (uint8_t)server.arg("rotor").toInt());
        prefs.putUInt("rbaud", (uint32_t)server.arg("rbaud").toInt());
        prefs.putInt("cat", server.arg("cat").toInt());
        prefs.putInt("cbaud", server.arg("cbaud").toInt());
        prefs.putString("civ", server.arg("civ"));
        prefs.putUChar("ffuente", (uint8_t)server.arg("ffuente").toInt());
        prefs.putUChar("pttmode", (uint8_t)server.arg("pttmode").toInt());
        prefs.putBool("qrp", server.hasArg("qrp") && server.arg("qrp") == "1");
        prefs.putFloat("wind_park", limP);
        prefs.putFloat("wind_desc", limD);
        prefs.putFloat("wind_tol", tol);
        prefs.putBool("ok", true);
        prefs.end();
        nvsUnlock();

        // Aplicar en caliente
        windLimiteParkingKmh    = limP;
        windLimiteDesparkingKmh = limD;
        windToleranciaDeg       = tol;
        bool heatOnRequest = server.hasArg("heat") && server.arg("heat") == "1";
        enviarComandoUDP(CMD_SET_HEAT, 0, 0, 0.0f, 0.0f, heatOnRequest ? 1 : 0);

        server.send(200, "text/html", "<h3>Guardado. Reiniciando...</h3>");
        delay(1000);
        ESP.restart();
    });

    // --- Enviar config al Esclavo ---
    server.on("/enviar_config", HTTP_POST, []() {
        if (!autorizado()) return;
        if (modoConfiguracionAP) {
            server.send(409, "text/html", "<h3>Sin enlace con el Esclavo</h3>");
            return;
        }
        enviarConfigAlEsclavo();
        server.sendHeader("Location", "/");
        server.send(302);
    });

    // --- API REST ---

    // Estado general
    server.on("/api/estado", HTTP_GET, []() {
        if (!autorizado()) return;
        EstadoUI ui;
        estadoLock();
        ui.tramaA     = telemetriaA;
        ui.tramaB     = telemetriaB;
        ui.frecuencia = frecuenciaCAT;
        ui.azObjetivo = targetAzimut;
        ui.elObjetivo = targetElevacion;
        ui.tx         = txActivoCAT;
        ui.modo       = modoAntenaActivo;
        ui.linkOk     = !errorComunicacion;
        ui.proto      = (protocoloRotorConfig == ROTOR_AUTO) ? protocoloRotorDetectado
                                                              : protocoloRotorConfig;
        estadoUnlock();

        String json = "{";
        json += "\"version\":\"" VERSION_FIRMWARE "\"";
        json += ",\"modoDegradado\":" + String((ui.tramaA.flags_sistema & FLAG_MODO_DEGRADADO) ? "true" : "false");
        json += ",\"flags\":" + String((unsigned long long)ui.tramaA.flags_sistema);
        json += ",\"antenaActiva\":" + String(ui.tramaA.antenaActiva);
        json += ",\"bandaActiva\":" + String(ui.tramaA.bandaActiva);
        json += ",\"perfilActivo\":" + String((unsigned)ui.tramaA.perfilActivo);
        json += ",\"errorComunicacion\":" + String(ui.linkOk ? "false" : "true");
        json += ",\"autotune\":" + String((int)estadoAutotune);
        json += ",\"tx\":" + String(ui.tx ? "true" : "false");
        json += ",\"frecuencia\":" + String((unsigned long long)ui.frecuencia);
        json += ",\"azimut\":" + String(ui.tramaA.angulo_brujula, 2);
        json += ",\"elevacion\":" + String(ui.tramaA.angulo_elevacion, 2);
        json += ",\"roe\":" + String(ui.tramaA.roe, 2);
        json += ",\"potencia\":" + String(ui.tramaA.potencia, 1);
        json += ",\"pttmode\":" + String((int)pttModo);
        json += ",\"qrp\":" + String(configRigQrp ? "true" : "false");
        json += "}";
        server.send(200, "application/json", json);
    });

    // Viento
    server.on("/api/wind", HTTP_GET, []() {
        if (!autorizado()) return;
        String json = "{";
        json += "\"speed_kmh\":" + String(windSpeedKmh, 1);
        json += ",\"dir_deg\":" + String(windDirDeg, 1);
        json += ",\"bearing\":" + String(windBearing);
        json += ",\"valid\":" + String(windValid ? "true" : "false");
        json += ",\"caotico\":" + String(windCaotico ? "true" : "false");
        json += ",\"rafaga\":" + String(windRafaga ? "true" : "false");
        json += ",\"sensor_error\":" + String(windSensorError ? "true" : "false");
        json += ",\"heat_on\":" + String(heatOn ? "true" : "false");
        json += ",\"parking_state\":" + String(parkingState);
        json += ",\"parking_motivo\":" + String(parkingMotivo);
        json += ",\"limit_parking_kmh\":" + String(windLimiteParkingKmh, 0);
        json += ",\"limit_desparking_kmh\":" + String(windLimiteDesparkingKmh, 0);
        json += ",\"tolerancia_deg\":" + String(windToleranciaDeg, 0);
        json += "}";
        server.send(200, "application/json", json);
    });

    // Umbrales de viento (POST)
    server.on("/api/windlimit", HTTP_POST, []() {
        if (!autorizado()) return;
        float limP = server.arg("parking").toFloat();
        float limD = server.arg("desparking").toFloat();
        float tol  = server.arg("tol").toFloat();
        if (limP < WIND_MIN_PARKING_KMH || limP > WIND_MAX_PARKING_KMH ||
            limD < WIND_MIN_DESPARKING_KMH || limD >= limP - 5.0f ||
            tol < WIND_MIN_TOLERANCIA_DEG || tol > WIND_MAX_TOLERANCIA_DEG) {
            server.send(400, "application/json", "{\"ok\":false,\"error\":\"rango\"}");
            return;
        }
        windLimiteParkingKmh    = limP;
        windLimiteDesparkingKmh = limD;
        windToleranciaDeg       = tol;
        guardarWindConfigNVS();
        enviarWindConfigAlEsclavo();
        server.send(200, "application/json", "{\"ok\":true}");
    });

    // Parking (POST: toggle/force/release)
    server.on("/api/parking", HTTP_POST, []() {
        if (!autorizado()) return;
        String accion = server.arg("accion");
        if (accion == "toggle") {
            if (parkingState == 2) enviarComandoUDP(CMD_DESPARKING);
            else                    enviarComandoUDP(CMD_FORZAR_PARKING);
        } else if (accion == "force") {
            enviarComandoUDP(CMD_FORZAR_PARKING);
        } else if (accion == "release") {
            enviarComandoUDP(CMD_DESPARKING);
        }
        server.send(200, "application/json", "{\"ok\":true}");
    });

    // Calefactor (POST)
    server.on("/api/heater", HTTP_POST, []() {
        if (!autorizado()) return;
        int on = server.arg("on").toInt();
        enviarComandoUDP(CMD_SET_HEAT, 0, 0, 0.0f, 0.0f, on ? 1 : 0);
        server.send(200, "application/json", "{\"ok\":true}");
    });

    // Antenas (GET)
    server.on("/api/antenas", HTTP_GET, []() {
        if (!autorizado()) return;
        estadoLock();
        String json = "{\"antenaActiva\":" + String(antenaActiva);
        json += ",\"bandaActiva\":" + String(bandaActiva);
        json += ",\"perfilActivo\":" + String((unsigned)perfilActivo);
        json += ",\"antenas\":[";
        for (uint8_t i = 0; i < MAX_ANTENAS; i++) {
            if (i) json += ",";
            json += "{\"id\":" + String(i);
            json += ",\"nombre\":\"" + String(nombreAntena(i)) + "\"";
            json += ",\"tipo\":" + String(antenas[i].tipo);
            json += ",\"motores\":" + String(antenas[i].motores);
            json += ",\"bandasActivas\":" + String((uint32_t)antenas[i].bandasActivas);
            json += ",\"reles\":" + String(releMapAntena[i]);
            json += "}";
        }
        json += "]}";
        estadoUnlock();
        server.send(200, "application/json", json);
    });

    // Seleccionar antena activa
    server.on("/api/antena", HTTP_POST, []() {
        if (!autorizado()) return;
        int id = server.arg("id").toInt();
        if (id >= 0 && id < MAX_ANTENAS) {
            aplicarAntenaActiva((uint8_t)id);
            enviarComandoUDP(CMD_SET_ANTENA, 0, 0, 0.0f, 0.0f, (uint8_t)id);
            server.send(200, "application/json", "{\"ok\":true}");
        } else {
            server.send(400, "application/json", "{\"ok\":false}");
        }
    });

    // Seleccionar banda activa
    server.on("/api/banda", HTTP_POST, []() {
        if (!autorizado()) return;
        int idx = server.arg("idx").toInt();
        if (idx >= 0 && idx < NUM_BANDAS_TOTALES) {
            aplicarBandaActiva((uint8_t)idx);
            enviarComandoUDP(CMD_SET_BANDA, 0, 0, 0.0f, 0.0f, (uint8_t)idx);
            server.send(200, "application/json", "{\"ok\":true}");
        } else {
            server.send(400, "application/json", "{\"ok\":false}");
        }
    });

    // Frecuencia (formulario HTML)
    server.on("/frecuencia", HTTP_POST, []() {
        if (sistemaConfigurado && !autorizado()) return;
        uint64_t hz = 0;
        if (!parsearFrecuenciaTexto(server.arg("hz"), hz)) {
            server.send(400, "text/html", "<h3>Frecuencia no válida</h3>");
            return;
        }
        fuenteFrecuencia = FUENTE_MANUAL;
        aplicarFrecuencia(hz, true);
        guardarConfiguracionNVS();
        Serial.printf("Frecuencia manual: %llu Hz\n", (unsigned long long)hz);
        server.sendHeader("Location", "/");
        server.send(302);
    });

    // Frecuencia (API JSON)
    server.on("/api/frecuencia", HTTP_POST, []() {
        if (!autorizado()) return;
        uint64_t hz = 0;
        if (!parsearFrecuenciaTexto(server.arg("hz"), hz)) {
            server.send(400, "application/json", "{\"ok\":false}");
            return;
        }
        fuenteFrecuencia = FUENTE_MANUAL;
        aplicarFrecuencia(hz, true);
        guardarConfiguracionNVS();
        server.send(200, "application/json",
                    "{\"ok\":true,\"hz\":" + String((unsigned long long)hz) + "}");
    });

    // 404 (portal cautivo o API)
    server.onNotFound([]() {
        if (modoConfiguracionAP) {
            server.sendHeader("Location", "/");
            server.send(302);
        } else {
            server.send(404, "application/json", "{\"ok\":false}");
        }
    });
}
// ============================================================================
// PORTAL CAUTIVO (ARRANQUE)
// ============================================================================
void iniciarPortalCautivo() {
    modoConfiguracionAP = true;
    WiFi.mode(WIFI_AP);
    esp_wifi_set_protocol(WIFI_IF_AP, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G |
                          WIFI_PROTOCOL_11N | WIFI_PROTOCOL_LR);
    IPAddress ipAP(WIFI_IP_MAESTRO);
    IPAddress gwAP(WIFI_IP_MAESTRO);
    IPAddress maskAP(WIFI_MASCARA);
    WiFi.softAPConfig(ipAP, gwAP, maskAP);
    WiFi.softAP(WIFI_SSID_DEFECTO, WIFI_PASS_DEFECTO);
    dnsServer.start(53, "*", ipAP);
    Serial.println("Portal cautivo iniciado en 192.168.0.4:80");
}

// ============================================================================
// TAREA DE COMUNICACIÓN UDP
// ============================================================================
void tareaComunicacionUDP(void* pvParameters) {
    esp_task_wdt_add(NULL);
    uint8_t bufIn[TAMANO_PAQUETE_UDP_MAX];
    uint8_t decOut[TAMANO_PAQUETE_UDP_MAX];
    unsigned long ultimoHeartbeat = 0;

    vTaskDelay(pdMS_TO_TICKS(1000));
    if (!modoConfiguracionAP) enviarComandoUDP(CMD_RESYNC);

    for (;;) {
        esp_task_wdt_reset();
        if (!modoConfiguracionAP && millis() - ultimoHeartbeat >= INTERVALO_HEARTBEAT_MS) {
            enviarComandoUDP(CMD_HEARTBEAT);
            ultimoHeartbeat = millis();
        }
        int len = udp.parsePacket();
        if (len > (int)(TAMANO_IV_GCM + TAMANO_TAG_GCM) &&
            len <= (int)TAMANO_PAQUETE_UDP_MAX) {
            IPAddress remota = udp.remoteIP();
            if (remota != ipEsclavo) { udp.clear(); vTaskDelay(pdMS_TO_TICKS(10)); continue; }
            size_t payloadLen = len - TAMANO_IV_GCM - TAMANO_TAG_GCM;
            udp.read(bufIn, len);
            if (descifrarPaqueteGCM(bufIn, payloadLen, decOut)) {
                ultimoPaqueteRecibido = millis();
                errorComunicacion = false;
                procesarTramaRecibida(decOut, payloadLen);
            } else {
                setFlagSistema(FLAG_AES_ERROR);
            }
        }
        if (!modoConfiguracionAP && millis() - ultimoPaqueteRecibido > TIMEOUT_ENLACE_MAESTRO) {
            errorComunicacion = true;
            if (autotuneActivoAhora()) solicitarAutotune(AT_SOL_ABORTAR);
        }
        vTaskDelay(pdMS_TO_TICKS(PERIODO_LOOP_MS));
    }
}

// ============================================================================
// TAREA DE PERIFÉRICOS SERIE (SC16IS752 del rotor + CAT)
// ============================================================================
void tareaPerifericosSerie(void* pvParameters) {
    esp_task_wdt_add(NULL);
    for (;;) {
        esp_task_wdt_reset();
        if (!modoConfiguracionAP) {
            leerPuertoRotorSC16();
            leerCAT();
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
// ============================================================================
// TAREA DE INTERFAZ DE USUARIO (encoder, botones físicos, botones táctiles, DWIN)
// ============================================================================
static void tomarSnapshotUI(EstadoUI& ui) {
    estadoLock();
    ui.tramaA      = telemetriaA;   // incluye perfilActivo (v1.0.18)
    ui.tramaB      = telemetriaB;   // 24 B con dia/mes/anio (v1.0.18)
    ui.frecuencia  = frecuenciaCAT;
    ui.azObjetivo  = targetAzimut;
    ui.elObjetivo  = targetElevacion;
    ui.tx          = txActivoCAT;
    ui.modo        = modoAntenaActivo;
    ui.linkOk      = !errorComunicacion;
    ui.proto       = (protocoloRotorConfig == ROTOR_AUTO) ? protocoloRotorDetectado
                                                          : protocoloRotorConfig;
    estadoUnlock();
}

void tareaInterfazUsuario(void* pvParameters) {
    esp_task_wdt_add(NULL);
    unsigned long ultimaPantalla = 0;

    // Solo escribimos los límites en la DWIN al arrancar y cuando cambian
    // (para no pisar la edición del usuario en los widgets numéricos).
    bool limitesEnviados = false;
    float lastWindPark = -1.0f, lastWindDesc = -1.0f, lastWindTol = -1.0f;

    for (;;) {
        esp_task_wdt_reset();

        // --------------------------------------------------------------------
        // Reset de fábrica (pulsación larga del PIN_RESET_FISICO)
        // --------------------------------------------------------------------
        if (digitalRead(PIN_RESET_FISICO) == LOW) {
            unsigned long t0 = millis();
            while (digitalRead(PIN_RESET_FISICO) == LOW) {
                esp_task_wdt_reset();
                vTaskDelay(pdMS_TO_TICKS(50));
                if (millis() - t0 > TIMEOUT_RESET_FABRICA_MS) {
                    Serial.println("RESET DE FÁBRICA: borrando NVS");
                    nvsLock();
                    prefs.begin("master9300", false);
                    prefs.clear();
                    prefs.end();
                    nvsUnlock();
                    delay(200);
                    ESP.restart();
                }
            }
        }

        servicioAutotune();

        if (!modoConfiguracionAP) {
            procesarBotonesFisicos();
            leerEncoderManual();

            // ----------------------------------------------------------------
            // Eventos táctiles de la DWIN
            // ----------------------------------------------------------------
            uint16_t vp = 0, val = 0;
            if (pantalla.leerEventoTactil(vp, val)) {
                // --- Botones principales (VPs "mágicos" definidos en la HMI) ---
                if (vp == 0x2000 && val == 1) {
                    solicitarAutotune(AT_SOL_INICIAR);
                } else if (vp == 0x2002 && val == 1) {
                    enviarComandoUDP(CMD_SAVE);
                } else if (vp == 0x2006 && val == 1) {
                    enviarComandoUDP(CMD_CALIBRAR_BRUJULA);
                } else if (vp == 0x2008 && val == 1) {
                    enviarComandoUDP(CMD_STOP_ALL);
                } else if (vp == VP_BOTON_HOMING_C1 && val == 1) {
                    enviarComandoUDP(CMD_HOMING, 0, 0, 0.0f, 0.0f,
                                     HOMING_EJE_C1);
                } else if (vp == VP_BOTON_HOMING_C2 && val == 1) {
                    enviarComandoUDP(CMD_HOMING, 0, 0, 0.0f, 0.0f,
                                     HOMING_EJE_C2);
                } else if (vp == VP_BOTON_HOMING_M3 && val == 1) {
                    enviarComandoUDP(CMD_HOMING, 0, 0, 0.0f, 0.0f,
                                     HOMING_EJE_M3_AZIMUT);
                } else if (vp == VP_BOTON_HOMING_M4 && val == 1) {
                    enviarComandoUDP(CMD_HOMING, 0, 0, 0.0f, 0.0f,
                                     HOMING_EJE_M4_ELEVACION);
                }

                // --- Configuración de estación y teclados personalizados ---
                else if (vp == VP_EDITAR_INDICATIVO && val == 1) {
                    iniciarEdicionEstacion(ESTACION_CAMPO_INDICATIVO);
                } else if (vp == VP_EDITAR_PAIS && val == 1) {
                    iniciarEdicionEstacion(ESTACION_CAMPO_PAIS);
                } else if (vp == VP_EDITAR_REGION_IARU && val == 1) {
                    iniciarEdicionEstacion(ESTACION_CAMPO_REGION);
                } else if (vp == VP_EDITAR_LOCATOR && val == 1) {
                    iniciarEdicionEstacion(ESTACION_CAMPO_LOCATOR);
                } else if (vp == VP_LOCATOR_AUTO_GPS && val <= 1) {
                    locatorAutomaticoGPS = (val == 1);
                    locatorCandidatoGPS = "";
                    actualizarDatosEstacionDWIN();
                    if (guardarModoLocatorNVS()) {
                        mostrarEstadoConfigEstacion(
                            locatorAutomaticoGPS ? "Modo GPS activado"
                                                 : "Modo manual activado");
                    } else {
                        mostrarEstadoConfigEstacion("Error guardando modo locator");
                    }
                } else if (vp == VP_GUARDAR_ESTACION && val == 1) {
                    if (regionIARUUsuario > 3 ||
                        !validarLocatorMaidenhead(locatorUsuario)) {
                        Serial.println("DWIN: configuración de estación inválida");
                        mostrarEstadoConfigEstacion("Configuracion no valida");
                    } else if (guardarDatosEstacionNVS()) {
                        mostrarEstadoConfigEstacion("Configuracion guardada");
                        Serial.println("DWIN: configuración de estación guardada");
                    } else {
                        mostrarEstadoConfigEstacion("Error guardando configuracion");
                    }
                } else if (vp == VP_EVENTO_TECLADO_TEXTO) {
                    procesarTecladoTexto(val);
                } else if (vp == VP_EVENTO_TECLADO_NUMERICO) {
                    procesarTecladoNumerico(val);
                }

                // --- Botón APARCAR (toggle parking) ---
                else if (vp == VP_BOTON_PARKING && val == 1) {
                    if (parkingState == 2) {
                        enviarComandoUDP(CMD_DESPARKING);
                        Serial.println("PARKING: desforzado desde DWIN");
                    } else if (parkingState == 0) {
                        enviarComandoUDP(CMD_FORZAR_PARKING);
                        Serial.println("PARKING: forzado desde DWIN");
                    } else {
                        Serial.println("PARKING: activo por viento/enlace, espera");
                    }
                }

                // --- Botón GUARDAR LÍMITES de viento ---
                else if (vp == VP_BOTON_GUARDAR_LIMITES && val == 1) {
                    enviarWindConfigAlEsclavo();
                    Serial.println("VIENTO: umbrales enviados al Esclavo por DWIN");
                }

                // --- Edición de umbrales de viento desde la DWIN ---
                else if (vp == VP_LIMITE_PARKING_KMH) {
                    windLimiteParkingKmh = (float)val;
                    Serial.printf("VIENTO: parking editado a %.0f km/h\n",
                                  (double)windLimiteParkingKmh);
                } else if (vp == VP_LIMITE_DESPARKING_KMH) {
                    windLimiteDesparkingKmh = (float)val;
                    Serial.printf("VIENTO: desparking editado a %.0f km/h\n",
                                  (double)windLimiteDesparkingKmh);
                } else if (vp == VP_LIMITE_TOLERANCIA_DEG) {
                    windToleranciaDeg = (float)val;
                    Serial.printf("VIENTO: tolerancia editada a %.0f°\n",
                                  (double)windToleranciaDeg);
                }

                // ------------------------------------------------------------
                // NUEVO v1.0.18: botones táctiles C1+/C1-/C2+/C2-
                // Cada pulsación mueve el motor correspondiente ±50 pulsos
                // mediante CMD_MOVER_MANUAL (campo valor1=C1, valor2=C2).
                // ------------------------------------------------------------
                else if (vp == VP_BOTON_C1_MAS && val == 1) {
                    enviarComandoUDP(CMD_MOVER_MANUAL,  50, 0);
                    Serial.println("DWIN C1+: +50 pulsos");
                } else if (vp == VP_BOTON_C1_MENOS && val == 1) {
                    enviarComandoUDP(CMD_MOVER_MANUAL, -50, 0);
                    Serial.println("DWIN C1-: -50 pulsos");
                } else if (vp == VP_BOTON_C2_MAS && val == 1) {
                    enviarComandoUDP(CMD_MOVER_MANUAL, 0,  50);
                    Serial.println("DWIN C2+: +50 pulsos");
                } else if (vp == VP_BOTON_C2_MENOS && val == 1) {
                    enviarComandoUDP(CMD_MOVER_MANUAL, 0, -50);
                    Serial.println("DWIN C2-: -50 pulsos");
                }
            }

            // ----------------------------------------------------------------
            // Escritura de límites en DWIN sólo cuando cambian
            // (evita pisar la edición del usuario en la HMI)
            // ----------------------------------------------------------------
            if (!limitesEnviados ||
                windLimiteParkingKmh    != lastWindPark ||
                windLimiteDesparkingKmh != lastWindDesc ||
                windToleranciaDeg       != lastWindTol) {
                pantalla.escribirLimites((uint16_t)windLimiteParkingKmh,
                                          (uint16_t)windLimiteDesparkingKmh,
                                          (uint16_t)windToleranciaDeg);
                lastWindPark    = windLimiteParkingKmh;
                lastWindDesc    = windLimiteDesparkingKmh;
                lastWindTol     = windToleranciaDeg;
                limitesEnviados = true;
            }

            // ----------------------------------------------------------------
            // Refresco completo de la pantalla cada 250 ms.
            // PantallaDWIN.h v1.0.18 se encarga internamente de:
            //   · Perfil activo         -> VP_ICONO_PERFIL
            //   · Fecha GPS             -> VP_TEXTO_FECHA
            //   · Hora HH:MM            -> VP_TEXTO_HORA_MIN
            //   · Segundos              -> VP_TEXTO_SEGUNDOS
            //   · Viento vel/dir/grados -> VP_TEXTO_VIENTO_VEL/_DIR/_GRADOS
            //   · Icono viento          -> VP_ICONO_VIENTO
            //   · Aviso caótico         -> VP_TEXTO_VIENTO_CAOTICO
            //   · Estado botón APARCAR  -> VP_BOTON_PARKING_ESTADO
            //   · Calefactor            -> VP_ICONO_CALEFACTOR
            //   · Meteo, telemetría, condensadores, sintonía, acople
            //   · Botones C1±/C2±: NO necesitan escritura por firmware
            //     (la HMI los gestiona como imágenes estáticas)
            // ----------------------------------------------------------------
            if (millis() - ultimaPantalla >= PERIODO_ACTUALIZACION_DWIN_MS) {
                EstadoUI ui;
                tomarSnapshotUI(ui);
                actualizarLocatorAutomatico(ui.tramaB);

                const char* autotuneWarn = nullptr;
                if (estadoAutotune == AT_ESPERA_CONFIRMACION) {
                    autotuneWarn = "BAJA POTENCIA - Pulsa AUTOTUNE";
                }

                pantalla.actualizarInterfaz(ui.tramaA, ui.tramaB, ui.frecuencia,
                                            ui.linkOk, ui.tx,
                                            ui.modo, ui.proto,
                                            ui.azObjetivo, ui.elObjetivo,
                                            autotuneWarn);
                ultimaPantalla = millis();
            }
        }

        vTaskDelay(pdMS_TO_TICKS(PERIODO_UI_MS));
    }
}

// ============================================================================
// LOOP PRINCIPAL
// ============================================================================
void loop() {
    if (modoConfiguracionAP) dnsServer.processNextRequest();
    server.handleClient();
    vTaskDelay(pdMS_TO_TICKS(PERIODO_LOOP_MS));
}

// ============================================================================
// FIN DEL MAESTRO - v1.0.18
// ============================================================================
