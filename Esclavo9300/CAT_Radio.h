// ============================================================================
// CONTROLLER 9300 ARO/SAT - MOTOR CAT MULTIPROTOCOLO (CAT_Radio.h)
// Fichero: CAT_Radio.h
// Versión: 1.0.20
// Autor: EA2EBK
// Fecha: Diciembre 2026
// ============================================================================
// CAMBIOS v1.0.18 - v1.0.19 - v1.0.20
// --------------
//  · Sin cambios funcionales. Sólo actualización de versión para unificar
//    el proyecto v1.0.20.
// ============================================================================
// CODEC
// -----
// Un "codec" traduce entre el protocolo de un equipo y la API interna:
//   - frecuencia (Hz, uint64_t)
//   - PTT (on/off)
//   - potencia (0..255, escalada a cada protocolo)
// La lógica de banda/antena/autotune sigue viviendo en el Maestro.
//
// FASE 1 (este fichero): transporte serie TTL 3.3 V.
//   CAT_CIV           Icom CI-V (4 o 5 bytes BCD)
//   CAT_KENWOOD       Kenwood / Elecraft / QDX-QMX / Ten-Tec ASCII / Xiegu /
//                     Lab599: "FA...;" (11 dígitos Hz), "TX;"/"RX;"
//   CAT_YAESU_ASCII   FT-891/991, FTdx10/101/3000: "FA...;" (9 dígitos Hz),
//                     "TX1;"/"TX0;"
//   CAT_YAESU_BIN     FT-817/857/897/847/920: 5 bytes, opcode al final.
//                     Trama y orden de bytes verificados con FT857D.h/.cpp
//                     (F6CZV, derivada de Hamlib).
//   CAT_KENWOOD_HH    Kenwood TH-F6A/TH-F7E: "FQ <11 digitos>,<paso>\r".
//   CAT_KENWOOD_LEGACY  Serie TS-850/450/690: ASCII 8N2 sin PC.
//   CAT_UVK5          Quansheng UV-K5 con firmware F4HWN (CAT emulado).
//
// FASE 2 (pendiente, cliente TCP/UDP en el Maestro):
//   rigctld (4532), FlexRadio SmartSDR (4992), TCI (WebSocket), Flrig
//   (XML-RPC 12345), OpenHPSDR (UDP 1024).
//
// FASE 3 (propietarios, sin documentación pública):
//   Codan CICS, Barrett, R&S, Harris, Uniden, Alinco, AOR. Reservados.
// ============================================================================

#ifndef CAT_RADIO_H
#define CAT_RADIO_H

#include <Arduino.h>
#include <stdlib.h>
#include <string.h>

// ============================================================================
// CÓDIGOS DE PROTOCOLO
// ============================================================================

#define CAT_AUTO             4  // sonda automática
#define CAT_CIV              0  // Icom CI-V
#define CAT_KENWOOD          1  // Kenwood / Elecraft / QDX-QMX / Ten-Tec ASCII
#define CAT_YAESU_ASCII      2  // Yaesu moderno ASCII (9 dígitos Hz)
#define CAT_YAESU_BIN        3  // Yaesu clásico 5 bytes (BCD 10 Hz)
#define CAT_KENWOOD_HH       5  // Kenwood portátil TH-F6A/TH-F7E ("FQ"/"TX"/"RX")
#define CAT_KENWOOD_LEGACY   6  // Kenwood serie TS-850/450/690: ASCII 8N2, sin PC
#define CAT_UVK5             7  // Quansheng UV-K5 con firmware F4HWN (CAT emulado)

// Reservados para fases posteriores (no implementados todavía)
#define CAT_RIGCTLD       0x10
#define CAT_FLEXRADIO     0x11
#define CAT_TCI           0x12
#define CAT_FLRIG         0x13
#define CAT_OPENHPSDR     0x14
#define CAT_CODAN_CICS    0x20
#define CAT_BARRETT       0x21
#define CAT_ROHDE_SCHWARZ 0x22
#define CAT_HARRIS        0x23
#define CAT_UNIDEN        0x24
#define CAT_ALINCO        0x25
#define CAT_AOR           0x26
#define CAT_TENTEC        0x27  // usa CAT_KENWOOD por ahora

// Límites de cordura. Si un codec devuelve algo fuera de aquí, se descarta
// (evita actualizar la banda con una trama mal interpretada).
//
// CAT_FREQ_MAX_HZ = 60 GHz porque el plan de bandas del Controller 9300 llega
// a 47,2 GHz (banda 6mm). 60 GHz deja margen para futuras bandas EHF.

#ifndef CAT_FREQ_MIN_HZ
#define CAT_FREQ_MIN_HZ        100000ULL           // 100 kHz
#endif
#ifndef CAT_FREQ_MAX_HZ
#define CAT_FREQ_MAX_HZ        60000000000ULL      // 60 GHz
#endif
#ifndef CAT_FREQ_DEFECTO_HZ
#define CAT_FREQ_DEFECTO_HZ    14074000ULL         // 14.074 MHz (20m FT8)
#endif

// ============================================================================
// PARÁMETROS
// ============================================================================
#define CAT_POLL_MS          500   // periodo de sondeo si no hay transceive
#define CAT_POLL_CIV_MS     2000   // CI-V suele usar transceive: se sondea poco
                                   // para no interferir con otro maestro del bus
#define CAT_POLL_LEGACY_MS  1000   // TS-850/450/690 a 4800 8N2: más lento
#define CAT_SONDA_MS         300   // espera por codec durante la autodetección
#define CAT_TIMEOUT_TRAMA_MS 250   // trama truncada: descartar tras este tiempo
#define CAT_TAM_BUF          128   // buffer de recepción

// El manual del FT-857D documenta 4800 8N2, pero la librería FT857D de F6CZV
// (que usa SoftwareSerial, o sea 8N1) funciona en la práctica. Si tu equipo no
// responde con el valor por defecto, prueba a cambiar esta línea a 0.
#define CAT_YAESU_BIN_8N2     1

// ============================================================================
// CLASE PRINCIPAL
// ============================================================================
class CatRadio {
public:
    // Configura y arranca el puerto serie del CAT.
    void begin(HardwareSerial* uart, int rxPin, int txPin,
               uint32_t baud, uint8_t codec, uint8_t dirCIV) {
        _uart   = uart;
        _rxPin  = rxPin;
        _txPin  = txPin;
        _dirCIV = dirCIV ? dirCIV : 0x94;
        _idx    = 0;
        _frec   = 0;
        _stepHH = 0;
        _pttActivo  = false;
        _ultimoPoll = 0;
        _ultimoByteRx = 0;
        _codec  = codec;
        abrirPuerto(baud);          // tras fijar _codec: 8N1 u 8N2 según codec
    }

    // Cierre limpio: apaga PTT y libera el UART.
    void end() {
        if (_uart) {
            if (_pttActivo) ptt(false);   // no dejar el rig transmitiendo
            _uart->end();
        }
        _idx = 0;
        _frec = 0;
        _stepHH = 0;
        _codec = CAT_AUTO;
        _pttActivo  = false;
        _ultimoPoll = 0;
        _ultimoByteRx = 0;
    }

    // Cambia baudios y/o codec en caliente (portal de configuración).
    void reconfigurar(uint32_t baud, uint8_t codec, uint8_t dirCIV) {
        if (dirCIV) _dirCIV = dirCIV;
        if (_uart) {
            if (_pttActivo) ptt(false);
            while (_uart->available()) _uart->read();
        }
        _codec = codec;
        _idx = 0;
        _frec = 0;
        _stepHH = 0;
        _pttActivo  = false;
        _ultimoPoll = 0;
        _ultimoByteRx = 0;
        abrirPuerto(baud);
    }

    uint8_t codec() const { return _codec; }

    const char* nombreCodec() const {
        switch (_codec) {
            case CAT_CIV:         return "Icom CI-V";
            case CAT_KENWOOD:     return "Kenwood/Elecraft ASCII";
            case CAT_YAESU_ASCII: return "Yaesu ASCII";
            case CAT_YAESU_BIN:   return "Yaesu 5 bytes";
            case CAT_KENWOOD_HH:  return "Kenwood TH-F6/F7";
            case CAT_KENWOOD_LEGACY: return "Kenwood legacy (TS-850/450/690)";
            case CAT_UVK5:        return "Quansheng UV-K5 (F4HWN)";
            case CAT_AUTO:        return "Auto (sin detectar)";
            default:              return "desconocido";
        }
    }

    // ¿Este codec admite cambiar potencia desde CAT?
    // El TH-F6/F7 sí tiene comando PC, pero usa niveles discretos (H/L/EL) y
    // exige saber la banda activa: se deja fuera para que el autotune no crea
    // que ha bajado la potencia cuando no es así.
    // El TS-850 y compañía NO tienen comando PC en su juego de 31 comandos:
    // si el autotune "bajara" la potencia, transmitiría a plena potencia
    // barriendo el aro. Por eso se declara sin soporte.
    // El UV-K5 sí tiene PC, pero con 8 niveles fijos (20 mW a 5 W), no
    // porcentaje: se deja fuera por la misma razón.
    bool soportaPotencia() const {
        return _codec != CAT_YAESU_BIN && _codec != CAT_KENWOOD_HH &&
               _codec != CAT_KENWOOD_LEGACY && _codec != CAT_UVK5 &&
               _codec != CAT_AUTO;
    }

    // ¿Hay un codec válido al otro lado? Sin él no hay PTT por software.
    bool hayPtt() const { return _codec != CAT_AUTO; }

    // El TS-850/450/690 necesitan el switch REC/SEND del equipo en SEND
    // para que el comando "TX;" module de verdad. El Maestro puede avisar
    // al usuario en la UI.
    bool pttRequiereHardware() const {
        return _codec == CAT_KENWOOD_LEGACY;
    }

    // ¿Se han recibido bytes recientemente? Útil para diagnóstico en la UI.
    bool hayComunicacion() const {
        return _ultimoByteRx != 0 && (millis() - _ultimoByteRx) < 5000;
    }

    // ------------------------------------------------------------------------
    // Autodetección: prueba los codecs serie al baud actual (o barriendo
    // varios baudios si probarBaudios=true) y se queda con el primero que
    // conteste con una frecuencia válida.
    //
    // ATENCIÓN: es BLOQUEANTE. Tiempo típico de fallo: ~2,1 s (single baud)
    // / ~10,5 s (multi-baud). En el caso normal acierta en el primer codec
    // y tarda <400 ms. Llamar desde una tarea dedicada, NO desde loop() ni
    // desde la tarea que atiende UDP.
    // ------------------------------------------------------------------------
    bool sondear(uint8_t* detectado, bool probarBaudios = false) {
        if (!_uart) { _codec = CAT_AUTO; return false; }

        static const uint8_t candidatos[] = {
            CAT_CIV, CAT_KENWOOD, CAT_YAESU_ASCII, CAT_YAESU_BIN,
            CAT_KENWOOD_HH, CAT_KENWOOD_LEGACY, CAT_UVK5
        };
        static const uint32_t baudios[] = {
            9600, 4800, 38400, 19200, 57600
        };
        const uint8_t nCand = (uint8_t)(sizeof(candidatos) / sizeof(candidatos[0]));
        const uint8_t nBaud = probarBaudios
                            ? (uint8_t)(sizeof(baudios) / sizeof(baudios[0]))
                            : 1;

        const uint32_t baudOriginal = _baud;

        for (uint8_t bi = 0; bi < nBaud; bi++) {
            const uint32_t baudProbar = probarBaudios ? baudios[bi] : _baud;
            for (uint8_t i = 0; i < nCand; i++) {
                _codec = candidatos[i];
                abrirPuerto(baudProbar);
                _idx = 0;
                while (_uart->available()) _uart->read();

                // Dos intentos por codec: si el rig está en menú o se ha
                // perdido la primera trama, la segunda suele acertar.
                // Con multi-baud solo 1 intento para no eternizar el barrido.
                const uint8_t maxIntentos = probarBaudios ? 1 : 2;
                for (uint8_t intento = 0; intento < maxIntentos; intento++) {
                    pedirFrecuencia();
                    const unsigned long t0 = millis();
                    uint64_t hz = 0;
                    bool ok = false;
                    while (millis() - t0 < CAT_SONDA_MS) {
                        drenar();
                        if (parsear(&hz)) { ok = true; break; }
                        delay(5);
                    }
                    if (ok) {
                        _frec = hz;
                        _ultimoPoll   = millis();
                        _ultimoByteRx = millis();
                        if (detectado) *detectado = _codec;
                        Serial.printf("CAT: detectado %s @ %lu bps\n",
                                      nombreCodec(), (unsigned long)baudProbar);
                        return true;
                    }
                    // Reintento: limpiar y esperar un poco
                    delay(50);
                    while (_uart->available()) _uart->read();
                    _idx = 0;
                }
            }
        }

        // Fallo: restaurar UART a 8N1 del baud original para no dejarlo en 8N2
        _baud  = baudOriginal;
        _codec = CAT_AUTO;
        _idx   = 0;
        _frec  = 0;
        _stepHH = 0;
        if (_uart) {
            _uart->end();
            _uart->begin(_baud, SERIAL_8N1, _rxPin, _txPin);
        }
        Serial.println("CAT: no se ha detectado ningún equipo");
        return false;
    }

    // ------------------------------------------------------------------------
    // Llamar periódicamente. Devuelve true si hay una frecuencia NUEVA.
    // ------------------------------------------------------------------------
    bool poll(uint64_t* hz) {
        if (!_uart || _codec == CAT_AUTO) return false;

        drenar();
        uint64_t nueva = 0;
        bool hay = parsear(&nueva);

        if (hay) {
            _ultimoPoll = millis();
            if (nueva != _frec) {
                _frec = nueva;
                if (hz) *hz = nueva;
                return true;
            }
            return false;
        }

        // Sin transceive: pedir la frecuencia cada periodoPoll().
        if (millis() - _ultimoPoll >= periodoPoll()) {
            pedirFrecuencia();
            _ultimoPoll = millis();
        }
        return false;
    }

    // Última frecuencia conocida (aunque no sea nueva).
    uint64_t frecuencia() const { return _frec; }

    // ------------------------------------------------------------------------
    // Frecuencia y PTT
    // ------------------------------------------------------------------------
    bool fijarFrecuencia(uint64_t hz) {
        if (!_uart || _codec == CAT_AUTO) return false;
        if (hz < CAT_FREQ_MIN_HZ || hz > CAT_FREQ_MAX_HZ) return false;

        switch (_codec) {
            case CAT_CIV: {
                // 5 bytes BCD = 10 dígitos = 9.999.999.999 Hz como máximo.
                if (hz > 9999999999ULL) return false;
                uint8_t d[6];
                uint8_t bcd[5];
                uint64_t v = hz;
                for (int i = 0; i < 5; i++) {
                    uint8_t dec = (uint8_t)(v % 100);
                    bcd[i] = (uint8_t)(((dec / 10) << 4) | (dec % 10));
                    v /= 100;
                }
                // 0x05 = "send operating frequency".
                d[0] = 0x05;
                memcpy(d + 1, bcd, 5);
                enviarCIV(d, 6);
                return true;
            }
            case CAT_KENWOOD:
            case CAT_KENWOOD_LEGACY:
            case CAT_UVK5: {
                // 11 dígitos = hasta 99.999.999.999 Hz.
                if (hz > 99999999999ULL) return false;
                char s[20];
                snprintf(s, sizeof(s), "FA%011llu;", (unsigned long long)hz);
                enviarTexto(s);
                return true;
            }
            case CAT_YAESU_ASCII: {
                // 9 dígitos en Hz = hasta 999.999.999 Hz.
                // Antes se enviaba hz/100 con 9 dígitos, asumiendo unidades
                // de 10 Hz o 100 Hz, y se parseaba con v*10. El resultado era
                // 100× al escribir y 10× al leer. FT-891/991/FTdx usan Hz.
                if (hz > 999999999ULL) return false;
                char s[20];
                snprintf(s, sizeof(s), "FA%09llu;", (unsigned long long)hz);
                enviarTexto(s);
                return true;
            }
            case CAT_YAESU_BIN: {
                // 4 bytes BCD en unidades de 10 Hz = hasta 999.999.990 Hz.
                if (hz > 999999990ULL) return false;
                uint8_t p[5];
                uint64_t v = hz / 10;
                for (int i = 3; i >= 0; i--) {
                    uint8_t dec = (uint8_t)(v % 100);
                    p[i] = (uint8_t)(((dec / 10) << 4) | (dec % 10));
                    v /= 100;
                }
                p[4] = 0x01;
                enviar(p, 5);
                return true;
            }
            case CAT_KENWOOD_HH: {
                // 11 dígitos en Hz = hasta 99.999.999.999 Hz.
                if (hz > 99999999999ULL) return false;
                char s[24];
                snprintf(s, sizeof(s), "FQ %011llu,%u\r",
                         (unsigned long long)hz, (unsigned)_stepHH);
                enviarTexto(s);
                return true;
            }
            default: return false;
        }
    }

    // Fija la frecuencia y confirma que el rig la ha aceptado.
    // Imprescindible en autotune: si el rig está fuera de banda o en memoria
    // y no cambia, barrenaríamos el aro en la banda equivocada.
    // tolHz = UINT64_MAX -> tolerancia automática por codec.
    bool fijarFrecuenciaVerificada(uint64_t hz, uint64_t tolHz = UINT64_MAX) {
        if (!fijarFrecuencia(hz)) return false;
        if (tolHz == UINT64_MAX) {
            switch (_codec) {
                case CAT_YAESU_ASCII: tolHz = 0;  break;   // Hz exacto
                case CAT_YAESU_BIN:   tolHz = 10; break;
                case CAT_KENWOOD_HH:  tolHz = 25; break;   // depende del step
                default:              tolHz = 0;  break;
            }
        }
        const unsigned long t0 = millis();
        uint64_t rx = 0;
        while (millis() - t0 < 500) {
            drenar();
            if (parsear(&rx)) {
                _frec = rx;
                _ultimoPoll = millis();
                const uint64_t dif = (rx > hz) ? (rx - hz) : (hz - rx);
                return dif <= tolHz;
            }
            delay(10);
        }
        return false;
    }

    // on/off. Idempotente salvo forzar=true (reenviar si se sospecha que el
    // rig ha perdido el estado, p. ej. tras un timeout del propio equipo).
    bool ptt(bool on, bool forzar = false) {
        if (!_uart || _codec == CAT_AUTO) return false;
        if (on == _pttActivo && !forzar) return true;

        bool ok = false;
        switch (_codec) {
            case CAT_CIV: {
                uint8_t d[3] = { 0x1C, 0x00, on ? (uint8_t)0x01 : (uint8_t)0x00 };
                enviarCIV(d, 3);
                ok = true;
                break;
            }
            case CAT_KENWOOD:
            case CAT_KENWOOD_LEGACY:
            case CAT_UVK5:
                enviarTexto(on ? "TX;" : "RX;");
                ok = true;
                break;
            case CAT_YAESU_ASCII:
                enviarTexto(on ? "TX1;" : "TX0;");
                ok = true;
                break;
            case CAT_YAESU_BIN: {
                uint8_t p[5] = { 0, 0, 0, 0, on ? (uint8_t)0x08 : (uint8_t)0x88 };
                enviar(p, 5);
                ok = true;
                break;
            }
            case CAT_KENWOOD_HH:
                // TX transmite hasta que llega RX (manual TH-F6A/F7E, K6MAY v1.11)
                enviarTexto(on ? "TX\r" : "RX\r");
                ok = true;
                break;
            default:
                return false;
        }
        if (ok) _pttActivo = on;
        return ok;
    }

    // nivel 0..255 (el Maestro usa CAT_CIV_POTENCIA_MAX / CAT_ASCII_POTENCIA_MAX)
    bool fijarPotencia(uint8_t nivel) {
        if (!_uart || _codec == CAT_AUTO) return false;
        switch (_codec) {
            case CAT_CIV: {
                // 0x14 0x0A = set level -> RF power; el nivel se manda como
                // 3 dígitos BCD (0x000..0x255) en dos bytes.
                uint8_t d[4];
                d[0] = 0x14;                                   // set level
                d[1] = 0x0A;                                   // RF power
                d[2] = (uint8_t)(nivel / 100);                 // 0x00..0x02
                d[3] = (uint8_t)((((nivel / 10) % 10) << 4) | (nivel % 10));
                enviarCIV(d, 4);
                return true;
            }
            case CAT_KENWOOD:
            case CAT_YAESU_ASCII: {
                uint8_t pct = (uint8_t)(((uint16_t)nivel * 100U) / 255U);
                char s[12];
                snprintf(s, sizeof(s), "PC%03u;", (unsigned)pct);
                enviarTexto(s);
                return true;
            }
            default: return false;   // Yaesu 5 bytes y Kenwood legacy: sin comando
        }
    }

private:
    HardwareSerial* _uart = nullptr;
    int      _rxPin = -1;
    int      _txPin = -1;
    uint8_t  _codec = CAT_AUTO;
    uint8_t  _dirCIV = 0x94;
    uint32_t _baud = 9600;
    uint8_t  _buf[CAT_TAM_BUF];
    size_t   _idx = 0;
    uint64_t _frec = 0;
    unsigned long _ultimoPoll = 0;
    unsigned long _ultimoByteRx = 0;
    uint8_t  _stepHH = 0;      // ultimo paso de sintonia leido al TH-F6/F7
    bool     _pttActivo = false;

    // ------------------------------------------------------------------------
    // Puerto y transporte
    // ------------------------------------------------------------------------
    uint32_t periodoPoll() const {
        if (_codec == CAT_CIV)            return CAT_POLL_CIV_MS;
        if (_codec == CAT_KENWOOD_LEGACY) return CAT_POLL_LEGACY_MS;
        return CAT_POLL_MS;
    }

    void abrirPuerto(uint32_t baud) {
        _baud = baud;
        if (!_uart) return;
        // El CAT clásico de Yaesu (FT-817/857/897) y la serie Kenwood
        // TS-850/450/690 usan 8N2; el resto, 8N1.
        uint32_t cfg = SERIAL_8N1;
#if CAT_YAESU_BIN_8N2
        if (_codec == CAT_YAESU_BIN) cfg = SERIAL_8N2;
#endif
        if (_codec == CAT_KENWOOD_LEGACY) cfg = SERIAL_8N2;
        _uart->end();
        _uart->begin(baud, cfg, _rxPin, _txPin);
        _uart->flush();
    }

    void enviar(const uint8_t* d, size_t n) {
        if (!_uart) return;
        _uart->write(d, n);
        _uart->flush();
    }

    void enviarTexto(const char* s) {
        if (!_uart) return;
        _uart->write((const uint8_t*)s, strlen(s));
        _uart->flush();
    }

    // Trama CI-V: FE FE <dir> E0 <datos> FD
    void enviarCIV(const uint8_t* datos, size_t n) {
        if (!_uart) return;
        uint8_t cab[4] = { 0xFE, 0xFE, _dirCIV, 0xE0 };
        _uart->write(cab, 4);
        _uart->write(datos, n);
        _uart->write((uint8_t)0xFD);
        _uart->flush();
    }

    void pedirFrecuencia() {
        switch (_codec) {
            case CAT_CIV: {
                uint8_t d[1] = { 0x03 };   // read frequency
                enviarCIV(d, 1);
                break;
            }
            case CAT_KENWOOD:
            case CAT_UVK5:
            case CAT_YAESU_ASCII:
                enviarTexto("FA;");
                break;
            case CAT_KENWOOD_LEGACY:
                // IF devuelve la frecuencia EN PANTALLA (VFO o memoria), que es
                // lo que interesa; FA solo daría el VFO A.
                enviarTexto("IF;");
                break;
            case CAT_YAESU_BIN: {
                uint8_t p[5] = { 0, 0, 0, 0, 0x03 };
                enviar(p, 5);
                break;
            }
            case CAT_KENWOOD_HH:
                enviarTexto("FQ\r");
                break;
            default: break;
        }
    }

    // ------------------------------------------------------------------------
    // Recepción
    // ------------------------------------------------------------------------
    void drenar() {
        if (!_uart) return;
        // Bucle acotado: evita livelock si el rig escupe datos sin parar
        // (transceive denso, ruido en el cable).
        size_t maxIter = sizeof(_buf) * 4;
        while (_uart->available() > 0 && maxIter--) {
            if (_idx >= sizeof(_buf)) {
                // Descartar los 32 bytes más viejos conservando el resto
                constexpr size_t descartar = 32;
                memmove(_buf, _buf + descartar, sizeof(_buf) - descartar);
                _idx = sizeof(_buf) - descartar;
            }
            _buf[_idx++] = (uint8_t)_uart->read();
            _ultimoByteRx = millis();
        }
    }

    void consumir(size_t n) {
        if (n >= _idx) { _idx = 0; return; }
        memmove(_buf, _buf + n, _idx - n);
        _idx -= n;
    }

    static bool enRango(uint64_t hz) {
        return hz >= CAT_FREQ_MIN_HZ && hz <= CAT_FREQ_MAX_HZ;
    }

    // BCD Icom: LSB primero, n bytes -> hasta 2n dígitos decimales.
    // 5 bytes = 10 dígitos = hasta 9.999.999.999 Hz (9.999 GHz).
    // El límite artificial de 0xFFFFFFFF ya no aplica: con uint64_t
    // representamos hasta 10 GHz sin truncar.
    static bool bcdIcom(const uint8_t* d, size_t n, uint64_t& hz) {
        uint64_t v = 0, mult = 1;
        for (size_t k = 0; k < n; k++) {
            uint8_t bajo = d[k] & 0x0F;
            uint8_t alto = (d[k] >> 4) & 0x0F;
            if (bajo > 9 || alto > 9) return false;
            v += (uint64_t)bajo * mult; mult *= 10;
            v += (uint64_t)alto * mult; mult *= 10;
        }
        hz = v;
        return true;
    }

    // BCD Yaesu 5 bytes: 4 bytes MSB primero, unidades de 10 Hz.
    // Confirmado con la libreria FT857D.h/.cpp (F6CZV, a partir de Hamlib):
    // setFreq usa to_bcd_be(valor, 8) y el valor va en unidades de 10 Hz
    // (14.070 MHz -> 1.407.000 -> 0x01 0x40 0x70 0x00).
    static bool bcdYaesu(const uint8_t* d, uint64_t& hz) {
        uint64_t v = 0;
        for (int k = 0; k < 4; k++) {
            uint8_t alto = (d[k] >> 4) & 0x0F;
            uint8_t bajo = d[k] & 0x0F;
            if (alto > 9 || bajo > 9) return false;
            v = v * 100 + alto * 10 + bajo;
        }
        hz = v * 10;
        return true;
    }

    // El 5.º byte de la respuesta a "leer frecuencia" es el MODO, no un eco
    // del comando. Estos son los valores del manual del FT-857D.
    static bool modoYaesuValido(uint8_t m) {
        switch (m) {
            case 0x00:  // LSB
            case 0x01:  // USB
            case 0x02:  // CW
            case 0x03:  // CW-R
            case 0x04:  // AM
            case 0x06:  // WFM
            case 0x08:  // FM
            case 0x0A:  // DIG
            case 0x0C:  // PKT
            case 0x88:  // FM-N
            case 0xFC:  // PKT (algunos firmwares)
                return true;
            default:
                return false;
        }
    }

    // ------------------------------------------------------------------------
    // Interpretación de lo recibido según el codec
    // ------------------------------------------------------------------------
    bool parsear(uint64_t* hz) {
        if (_idx == 0) return false;
        // Trama truncada por ruido o desconexión: descartar.
        if (millis() - _ultimoByteRx > CAT_TIMEOUT_TRAMA_MS) {
            _idx = 0;
            return false;
        }

        switch (_codec) {
            case CAT_CIV: {
                size_t i = 0;
                while (i + 5 < _idx) {
                    if (_buf[i] != 0xFE || _buf[i + 1] != 0xFE) { i++; continue; }
                    size_t fd = i + 2;
                    while (fd < _idx && _buf[fd] != 0xFD) fd++;
                    if (fd >= _idx) break;              // trama incompleta
                    size_t largo = fd - i + 1;
                    if (largo < 6) { i = fd + 1; continue; }

                    // Validar direcciones: <to> debe ser nosotros (0xE0) o
                    // broadcast (0x00); <from> debe ser SIEMPRE nuestro rig
                    // (_dirCIV). Evita que un equipo vecino en transceive nos
                    // cambie la frecuencia. Si _dirCIV==0x00 (broadcast),
                    // aceptamos cualquier origen.
                    uint8_t to   = _buf[i + 2];
                    uint8_t from = _buf[i + 3];
                    uint8_t cmd  = _buf[i + 4];
                    if (to != 0xE0 && to != 0x00) { i = fd + 1; continue; }
                    if (_dirCIV != 0x00 && from != _dirCIV) { i = fd + 1; continue; }

                    size_t datos = largo - 6;
                    if ((cmd == 0x03 || cmd == 0x00) &&
                        (datos == 4 || datos == 5)) {
                        uint64_t f = 0;
                        if (bcdIcom(_buf + i + 5, datos, f) && enRango(f)) {
                            consumir(fd + 1);
                            *hz = f;
                            return true;
                        }
                    }
                    i = fd + 1;
                }
                if (i > 0) consumir(i);
                return false;
            }

            case CAT_KENWOOD:
            case CAT_KENWOOD_LEGACY:
            case CAT_UVK5:
            case CAT_YAESU_ASCII: {
                // Respuestas admitidas:
                //   "FA" + 9/11 digitos + ";"   (Kenwood 11, Yaesu ASCII 9)
                //   "IF" + 11 digitos + ...     (estado completo, TS-850)
                // En ambos casos los dígitos están en Hz.
                for (size_t i = 0; i + 3 < _idx; i++) {
                    bool esIF = false;
                    if (_buf[i] == 'F' && _buf[i + 1] == 'A') {
                        esIF = false;
                    } else if (_codec != CAT_YAESU_ASCII &&
                               _buf[i] == 'I' && _buf[i + 1] == 'F') {
                        esIF = true;
                    } else {
                        continue;
                    }

                    size_t j = i + 2;
                    uint64_t v = 0;
                    size_t digitos = 0;
                    while (j < _idx && _buf[j] >= '0' && _buf[j] <= '9' && digitos < 12) {
                        v = v * 10 + (_buf[j] - '0');
                        j++; digitos++;
                    }
                    if (j >= _idx) return false;         // aún sin terminar

                    size_t fin;
                    if (esIF) {
                        // La trama IF es larga: hay que buscar su ';'
                        fin = j;
                        while (fin < _idx && _buf[fin] != ';') fin++;
                        if (fin >= _idx) return false;   // incompleta
                    } else {
                        if (_buf[j] != ';' || digitos < 5) continue;
                        fin = j;
                    }
                    consumir(fin + 1);

                    // Yaesu ASCII: v ya está en Hz (9 dígitos).
                    // Kenwood: v ya está en Hz (11 dígitos).
                    // El bug anterior aplicaba v*10 a Yaesu ASCII, lo que
                    // daba 10× el valor real.
                    uint64_t f = v;
                    if (!enRango(f)) return false;
                    *hz = f;
                    return true;
                }
                // Sin FA/IF: descartar basura (respuestas ID, ?, E) pero
                // conservando los últimos bytes por si hay una trama a medias.
                if (_idx > 48) consumir(_idx - 16);
                return false;
            }

            case CAT_YAESU_BIN: {
                // Respuesta: {D1,D2,D3,D4,MODO} — 5 bytes.
                // D1-D4 = frecuencia BCD (MSB primero, unidades de 10 Hz) y el
                // quinto byte es el modo, NO un eco del opcode 0x03.
                while (_idx >= 5) {
                    uint64_t f = 0;
                    if (bcdYaesu(_buf, f) && enRango(f) && modoYaesuValido(_buf[4])) {
                        consumir(5);
                        *hz = f;
                        return true;
                    }
                    consumir(1);
                }
                return false;
            }

            case CAT_KENWOOD_HH: {
                // Respuesta del TH-F6/F7: "FQ 00142000000,0\r"
                // 11 digitos en Hz y un digito de paso tras la coma.
                for (size_t i = 0; i + 3 < _idx; i++) {
                    if (_buf[i] != 'F' || _buf[i + 1] != 'Q') continue;
                    size_t j = i + 2;
                    while (j < _idx && _buf[j] == ' ') j++;

                    size_t k = j;
                    uint64_t v = 0;
                    while (k < _idx && (k - j) < 11 &&
                           _buf[k] >= '0' && _buf[k] <= '9') {
                        v = v * 10 + (uint64_t)(_buf[k] - '0');
                        k++;
                    }
                    if ((k - j) < 11) return false;   // faltan digitos

                    // Paso de sintonia tras la coma (opcional)
                    size_t m = k;
                    while (m < _idx && _buf[m] == ' ') m++;
                    if (m < _idx && _buf[m] == ',') {
                        m++;
                        while (m < _idx && _buf[m] == ' ') m++;
                        if (m < _idx && _buf[m] >= '0' && _buf[m] <= '9')
                            _stepHH = (uint8_t)(_buf[m] - '0');
                    }

                    size_t fin = k;
                    while (fin < _idx && _buf[fin] != '\r' && _buf[fin] != '\n') fin++;
                    if (fin < _idx) fin++;            // incluir el CR
                    consumir(fin);

                    if (!enRango(v)) return false;
                    *hz = v;
                    return true;
                }
                // Sin "FQ": descartar basura antigua (respuestas N, O, ?)
                if (_idx > 48) consumir(_idx - 16);
                return false;
            }

            default:
                _idx = 0;
                return false;
        }
    }
};

#endif // CAT_RADIO_H

