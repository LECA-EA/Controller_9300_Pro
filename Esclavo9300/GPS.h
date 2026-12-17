// ============================================================================
// CONTROLLER 9300 ARO/SAT - GESTIÓN DEL GPS (GPS.h)
// Fichero: GPS.h
// Versión: 1.0.20
// Autor: EA2EBK
// Fecha: Diciembre 2026
// ============================================================================
// CAMBIOS v1.0.19 - v1.0.20
// --------------
//  · Sin cambios funcionales. Sólo actualización de versión para unificar
//    el proyecto v1.0.20.
// ============================================================================
// Hardware: GPS QUESCAN G10A-F30 UBX M10 (o NEO-6M compatible).
//   - UART1 del ESP32-S3 (RX=17, TX=18 por defecto, configurables).
//   - 9600 8N1 por defecto (4800..921600 configurable en caliente).
//
// CAMBIOS v1.0.18
// ---------------
//  · Se añaden getters dia(), mes(), anio() que exponen la fecha del GPS.
//  · obtenerTramaB() rellena dia, mes y anio (nuevos campos de
//    PayloadTramaB v1.0.18) además de la hora UTC.
//  · Si la fecha del GPS no es válida, los 3 campos se envían a 0.
//
// USO:
//   GPSManager gps;
//   gps.begin(&Serial1, PIN_GPS_RX, PIN_GPS_TX, 9600, flagsSistema);
//   ...
//   gps.leer(flagsSistema);            // procesa bytes NMEA
//   PayloadTramaB trama;
//   gps.obtenerTramaB(trama);          // rellena la trama completa
//
// COMPORTAMIENTO:
//  - Fix válido si location.isValid() && age < 2 s.
//  - FLAG_GPS_ERROR si no hay fix válido.
//  - FLAG_GPS_DEG si el módulo lleva >10 s sin enviar NMEA.
//  - La fecha solo es válida si gps.date.isValid() devuelve true.
// ============================================================================

#ifndef GPS_9300_H
#define GPS_9300_H

#include <Arduino.h>
#include <TinyGPSPlus.h>
#include "Protocolo9300.h"     // FLAG_GPS_ERROR, FLAG_GPS_DEG
#include "Payload.h"           // PayloadTramaB

// ============================================================================
// CONSTANTES
// ============================================================================
#define GPS_BAUD_DEFECTO          9600
#define GPS_BAUD_MIN              4800
#define GPS_BAUD_MAX              921600
#define GPS_FIX_TIMEOUT_MS        2000     // edad máxima de una posición válida
#define GPS_TIMEOUT_SIN_DATOS_MS  10000    // si no llega nada en 10 s, FLAG_GPS_DEG
#define GPS_BUFFER_RX             512      // bytes que se leen de golpe del UART

// ============================================================================
// CLASE GPS MANAGER
// ============================================================================
class GPSManager {
public:
    GPSManager() : _serial(nullptr) {}

    // Inicializa el UART del GPS.
    bool begin(HardwareSerial* serial, int rxPin, int txPin,
               uint32_t baud, uint64_t& flagsSistema) {
        if (!serial) {
            flagsSistema |= FLAG_GPS_ERROR;
            return false;
        }
        _serial = serial;
        _rxPin  = rxPin;
        _txPin  = txPin;
        _baud   = baud;

        _serial->begin(_baud, SERIAL_8N1, _rxPin, _txPin);
        _ultimoByteMs = millis();
        _fixValido    = false;

        flagsSistema |= FLAG_GPS_ERROR;
        flagsSistema &= ~FLAG_GPS_DEG;

        Serial.printf("GPS UART1 inicializado a %lu bps (RX=%d TX=%d)\n",
                      (unsigned long)_baud, _rxPin, _txPin);
        return true;
    }

    void setBaud(uint32_t baud) {
        if (!_serial) return;
        if (baud < GPS_BAUD_MIN || baud > GPS_BAUD_MAX) return;
        _baud = baud;
        _serial->end();
        _serial->begin(_baud, SERIAL_8N1, _rxPin, _txPin);
        Serial.printf("GPS: baudios cambiados a %lu\n", (unsigned long)_baud);
    }

    void leer(uint64_t& flagsSistema) {
        if (!_serial) return;

        int procesados = 0;
        while (_serial->available() > 0 && procesados < GPS_BUFFER_RX) {
            char c = (char)_serial->read();
            _gps.encode(c);
            procesados++;
        }

        if (procesados > 0) {
            _ultimoByteMs = millis();
            flagsSistema &= ~FLAG_GPS_DEG;
        } else if (millis() - _ultimoByteMs > GPS_TIMEOUT_SIN_DATOS_MS) {
            flagsSistema |= FLAG_GPS_DEG;
        }

        _fixValido = _gps.location.isValid() &&
                     _gps.location.age() < GPS_FIX_TIMEOUT_MS;

        if (_fixValido) flagsSistema &= ~FLAG_GPS_ERROR;
        else            flagsSistema |=  FLAG_GPS_ERROR;
    }

    // Rellena un PayloadTramaB con el estado actual del GPS.
    // v1.0.18: añade dia, mes, anio si la fecha es válida.
    void obtenerTramaB(PayloadTramaB& trama) const {
        memset(&trama, 0, sizeof(trama));
        trama.idTrama        = TRAMA_GPS_B;
        trama.gps_fix_valido = _fixValido ? 1 : 0;

        uint32_t sats = _gps.satellites.isValid() ? _gps.satellites.value() : 0;
        if (sats > 255) sats = 255;
        trama.sat_usados = (uint8_t)sats;
        trama.sat_total  = (uint8_t)sats;

        if (_gps.location.isValid()) {
            trama.latitud  = (float)_gps.location.lat();
            trama.longitud = (float)_gps.location.lng();
        } else {
            trama.latitud  = 0.0f;
            trama.longitud = 0.0f;
        }
        trama.altitud = _gps.altitude.isValid() ? (float)_gps.altitude.meters() : 0.0f;

        // Hora UTC en segundos desde medianoche
        trama.hora_utc = _gps.time.isValid()
                         ? (uint32_t)(_gps.time.hour()   * 3600UL +
                                      _gps.time.minute() * 60UL   +
                                      _gps.time.second())
                         : 0;

        // Fecha (v1.0.18)
        if (_gps.date.isValid()) {
            trama.dia  = (uint8_t)_gps.date.day();
            trama.mes  = (uint8_t)_gps.date.month();
            trama.anio = (uint16_t)_gps.date.year();
        } else {
            trama.dia  = 0;
            trama.mes  = 0;
            trama.anio = 0;
        }
    }

    // ---- Getters de estado -------------------------------------------------

    bool   hayFix()         const { return _fixValido; }
    bool   moduloResponde() const {
        return _serial && (millis() - _ultimoByteMs) < GPS_TIMEOUT_SIN_DATOS_MS;
    }
    uint32_t satelites()    const {
        return _gps.satellites.isValid() ? _gps.satellites.value() : 0;
    }
    double latitud()        const {
        return _gps.location.isValid() ? _gps.location.lat() : 0.0;
    }
    double longitud()       const {
        return _gps.location.isValid() ? _gps.location.lng() : 0.0;
    }
    double altitud()        const {
        return _gps.altitude.isValid() ? _gps.altitude.meters() : 0.0;
    }
    uint32_t edadFixMs()    const {
        return _gps.location.isValid() ? _gps.location.age() : 0xFFFFFFFF;
    }
    uint32_t horaUTC()      const {
        return _gps.time.isValid()
               ? (uint32_t)(_gps.time.hour() * 3600UL +
                            _gps.time.minute() * 60UL +
                            _gps.time.second())
               : 0;
    }

    // ---- Getters de fecha (v1.0.18) ---------------------------------------

    bool tieneFecha() const { return _gps.date.isValid(); }
    uint8_t dia()  const {
        return _gps.date.isValid() ? (uint8_t)_gps.date.day()   : 0;
    }
    uint8_t mes()  const {
        return _gps.date.isValid() ? (uint8_t)_gps.date.month() : 0;
    }
    uint16_t anio() const {
        return _gps.date.isValid() ? (uint16_t)_gps.date.year() : 0;
    }

    // ---- Diagnóstico -------------------------------------------------------

    void imprimirEstado() const {
        if (!_serial) { Serial.println("GPS: no inicializado"); return; }
        Serial.printf("GPS: fix=%d sats=%u edad=%lu ms pos=(%.5f, %.5f) alt=%.1f m "
                      "utc=%02lu:%02lu:%02lu fecha=%04u-%02u-%02u\n",
                      _fixValido ? 1 : 0,
                      (unsigned)satelites(),
                      (unsigned long)edadFixMs(),
                      latitud(), longitud(), altitud(),
                      (unsigned long)(horaUTC() / 3600),
                      (unsigned long)((horaUTC() % 3600) / 60),
                      (unsigned long)(horaUTC() % 60),
                      (unsigned)anio(), (unsigned)mes(), (unsigned)dia());
    }

    uint32_t sentenciasOk()       const { return _gps.passedChecksum(); }
    uint32_t sentenciasFallidas() const { return _gps.failedChecksum(); }

private:
    HardwareSerial* _serial      = nullptr;
    int             _rxPin       = -1;
    int             _txPin       = -1;
    uint32_t        _baud        = GPS_BAUD_DEFECTO;
    unsigned long   _ultimoByteMs = 0;
    bool            _fixValido   = false;
    mutable TinyGPSPlus     _gps;   // <-- Añadir 'mutable'
};

#endif // GPS_9300_H
