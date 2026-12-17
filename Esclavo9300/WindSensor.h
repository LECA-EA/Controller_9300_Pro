// ============================================================================
// CONTROLLER 9300 ARO/SAT - SENSOR DE VIENTO (WindSensor.h)
// Fichero: WindSensor.h
// Versión: 1.0.20
// Autor: EA2EBK
// Fecha: Diciembre 2026
// ============================================================================
// CAMBIOS v1.0.18 - v1.0.19 - v1.0.20
// --------------
//  · Sin cambios funcionales. Sólo actualización de versión para unificar
//    el proyecto v1.0.20.
// ============================================================================
// Hardware: XS-WSDS01 (Veinasa), Modbus RTU sobre RS-485, 9600 8N1, addr 0x01.
// Conexión: SC16IS752 (I2C 0x48) + MAX13487E (auto-DE/RE).
//
// REGISTROS MODBUS (holding, FC 0x03):
//   0x0000 : velocidad m/s ×10
//   0x0001 : escala Beaufort (0..12)
//   0x0002 : velocidad km/h ×100
//   0x0003 : dirección ×10 (0.0 .. 360.0°)
//   0x0004 : rumbo (0..15, N..NNW)
//   0x006B : calefactor (0=off, 1=on) — FC 0x06 para escribir
//
// BUFFER:
//   - 3000 muestras × 8 B = 24 KB (5 min a 10 Hz).
//   - 30 consolidados × 8 B = 240 B (uno cada 10 s).
//   - La velocidad y la dirección medias se calculan sobre los
//     consolidados (ventana de 60 s = últimos 6 consolidados).
//
// CAÓTICO:
//   - σ circular de los últimos 6 consolidados.
//   - Si σ > 45° durante 6 consolidados consecutivos → caótico.
//   - Si σ < 20° durante 12 consolidados consecutivos → normal.
//   - Zona muerta (20°..45°): no cambia el estado.
// ============================================================================

#ifndef WINDSENSOR_9300_H
#define WINDSENSOR_9300_H

#include <Arduino.h>
#include <math.h>
#include "SC16IS752.h"

// ============================================================================
// CONSTANTES
// ============================================================================
#define WIND_SAMPLE_MS              100       // 10 Hz
#define WIND_BUFFER_SIZE            3000      // 5 min a 10 Hz
#define WIND_CONSOLIDADO_MS         10000     // 1 consolidado cada 10 s
#define WIND_CONSOLIDADOS           30        // 5 min / 10 s

#define WIND_UMBRAL_RAFAGA_KMH      72.0f     // ráfaga aislada (60 × 1.2)
#define WIND_UMBRAL_CAOTICO_DEG     45.0f     // entra en caótico
#define WIND_UMBRAL_SALIDA_DEG      20.0f     // sale de caótico
#define WIND_CONSEC_CAOTICO         6         // 6 × 10 s = 60 s
#define WIND_CONSEC_SALIDA          12        // 12 × 10 s = 120 s
#define WIND_DATOS_FRESCOS_MS       5000      // <5 s = datos frescos

#define WIND_TIMEOUT_MODBUS_MS      200
#define WIND_REINTENTO_FALLO_MS     1000      // si falla, esperar 1 s

#define WIND_MODBUS_ADDR_DEFECTO    0x01
#define WIND_MODBUS_FC_READ         0x03
#define WIND_MODBUS_FC_WRITE        0x06

#define WIND_REG_SPEED_MS           0x0000
#define WIND_REG_LEVEL              0x0001
#define WIND_REG_SPEED_KMH          0x0002
#define WIND_REG_DIR                0x0003
#define WIND_REG_BEARING            0x0004
#define WIND_REG_HEAT               0x006B

// ============================================================================
// STRUCTS
// ============================================================================
struct MuestraViento {
    uint16_t speed_kmh_x10;   // km/h ×10
    uint16_t dir_deg_x10;     // grados ×10
    uint8_t  bearing;         // 0..15
    uint8_t  beaufort;        // 0..12
    uint16_t reservado;
};

struct EstadisticasViento {
    float velocidadKmh;          // media de los últimos 60 s
    float direccionMediaDeg;     // media vectorial (0..360)
    float desviacionCircularDeg; // σ circular
    bool  caotico;
    bool  rafaga;
    bool  frescos;
};

// ============================================================================
// CLASE WIND SENSOR MANAGER
// ============================================================================
class WindSensorManager {
public:
    WindSensorManager() {}

    // Asocia el driver SC16IS752 ya inicializado. No hace tráfico Modbus
    // hasta la primera llamada a actualizar().
    void begin(SC16IS752* sc16, uint8_t modbusAddr = WIND_MODBUS_ADDR_DEFECTO) {
        _sc16       = sc16;
        _modbusAddr = modbusAddr;
        _idxMuestra     = 0;
        _idxConsolidado = 0;
        _muestrasEnBuffer     = 0;
        _consolidadosEnBuffer = 0;
        _ultimaMuestraMs      = 0;
        _ultimaConsolidacionMs = 0;
        _ultimoExitoMs        = 0;
        _ultimoIntentoMs      = 0;
        _caotico               = false;
        _consecCaotico         = 0;
        _consecNormal          = 0;
        _calefactorOn          = false;
        _sensorOk              = false;
        _contadorErrores       = 0;
        _ultimaVel             = 0.0f;
        _ultimaDir             = 0.0f;
        _hayRafaga             = false;
        _estadisticas          = EstadisticasViento();
    }

    // Llamar a 10 Hz desde tareaViento.
    // Hace la lectura Modbus, añade la muestra al buffer circular y, si
    // toca, consolida. Devuelve true si la lectura ha sido correcta.
    bool actualizar() {
        if (!_sc16) return false;
        unsigned long ahora = millis();

        // Si el sensor falló en el intento anterior, esperar
        // WIND_REINTENTO_FALLO_MS antes de reintentar. Esto evita que la
        // tarea se quede 200 ms por ciclo si el sensor está desconectado.
        if (!_sensorOk && _ultimoIntentoMs != 0 &&
            (ahora - _ultimoIntentoMs) < WIND_REINTENTO_FALLO_MS) {
            return false;
        }
        _ultimoIntentoMs = ahora;

        if (!leerModbus()) {
            _contadorErrores++;
            if (_contadorErrores >= 3) _sensorOk = false;
            return false;
        }

        _contadorErrores = 0;
        _sensorOk = true;
        _ultimoExitoMs = ahora;
        _ultimaMuestraMs = ahora;

        // Añadir muestra al buffer circular.
        anadirMuestra(_muestraActual);

        // Consolidar si toca.
        if (_muestrasEnBuffer > 0 &&
            (ahora - _ultimaConsolidacionMs) >= WIND_CONSOLIDADO_MS) {
            consolidar();
            recalcularCaotico();
            _ultimaConsolidacionMs = ahora;
        }

        return true;
    }

    // Enciende / apaga el calefactor. Devuelve true si el sensor confirmó.
    bool setCalefactor(bool on) {
        if (!_sc16) return false;
        if (_calefactorOn == on) return true;

        uint8_t buf[8];
        buf[0] = _modbusAddr;
        buf[1] = WIND_MODBUS_FC_WRITE;
        buf[2] = (uint8_t)(WIND_REG_HEAT >> 8);
        buf[3] = (uint8_t)(WIND_REG_HEAT & 0xFF);
        buf[4] = 0x00;
        buf[5] = on ? 0x01 : 0x00;
        uint16_t crc = crc16Modbus(buf, 6);
        buf[6] = (uint8_t)(crc & 0xFF);
        buf[7] = (uint8_t)(crc >> 8);

        // Vaciar RX y enviar.
        while (_sc16->available() > 0) _sc16->read();
        _sc16->write(buf, 8);

        // Esperar respuesta (8 B eco).
        uint32_t t0 = millis();
        uint8_t resp[8];
        size_t n = 0;
        while (millis() - t0 < WIND_TIMEOUT_MODBUS_MS && n < 8) {
            if (_sc16->available() > 0) resp[n++] = (uint8_t)_sc16->read();
        }

        // El sensor devuelve la misma trama si OK.
        bool ok = (n == 8) && (memcmp(buf, resp, 8) == 0);
        if (ok) {
            _calefactorOn = on;
            Serial.printf("VIENTO: calefactor %s\n", on ? "ON" : "OFF");
        } else {
            Serial.printf("VIENTO: error al cambiar calefactor (n=%u)\n", (unsigned)n);
        }
        return ok;
    }

    // ---- Getters -----------------------------------------------------------

    float velocidadKmh() const        { return _estadisticas.velocidadKmh; }
    float velocidadInstantaneaKmh() const { return _ultimaVel; }
    float direccionMediaDeg() const   { return _estadisticas.direccionMediaDeg; }
    float direccionInstantaneaDeg() const { return _ultimaDir; }
    float desviacionCircularDeg() const { return _estadisticas.desviacionCircularDeg; }
    bool  esCaotico() const           { return _caotico; }
    bool  hayRafaga() const           { return _hayRafaga; }
    bool  haySensorOk() const         { return _sensorOk; }
    bool  calefactorActivo() const    { return _calefactorOn; }
    uint32_t contadorErrores() const  { return _contadorErrores; }
    uint32_t tiempoSinDatosMs() const {
        if (_ultimoExitoMs == 0) return 0xFFFFFFFF;
        return millis() - _ultimoExitoMs;
    }
    bool datosFrescos() const {
        return _sensorOk && tiempoSinDatosMs() < WIND_DATOS_FRESCOS_MS;
    }

    EstadisticasViento estadisticas() const { return _estadisticas; }

    // ---- Diagnóstico -------------------------------------------------------

    void imprimirEstado() const {
        Serial.printf("VIENTO: ok=%d vel=%.1f km/h dir=%.1f° sigma=%.1f caotico=%d rafaga=%d heat=%d err=%lu\n",
                      _sensorOk ? 1 : 0,
                      _estadisticas.velocidadKmh,
                      _estadisticas.direccionMediaDeg,
                      _estadisticas.desviacionCircularDeg,
                      _caotico ? 1 : 0,
                      _hayRafaga ? 1 : 0,
                      _calefactorOn ? 1 : 0,
                      (unsigned long)_contadorErrores);
    }

private:
    // =========================================================================
    // Estado
    // =========================================================================
    SC16IS752* _sc16           = nullptr;
    uint8_t    _modbusAddr     = WIND_MODBUS_ADDR_DEFECTO;

    MuestraViento _buffer[WIND_BUFFER_SIZE];
    MuestraViento _consolidados[WIND_CONSOLIDADOS];

    uint16_t _idxMuestra         = 0;
    uint8_t  _idxConsolidado     = 0;
    uint16_t _muestrasEnBuffer   = 0;
    uint8_t  _consolidadosEnBuffer = 0;

    unsigned long _ultimaMuestraMs       = 0;
    unsigned long _ultimaConsolidacionMs = 0;
    unsigned long _ultimoExitoMs         = 0;
    unsigned long _ultimoIntentoMs       = 0;

    MuestraViento _muestraActual = {0, 0, 0, 0, 0};
    float         _ultimaVel     = 0.0f;
    float         _ultimaDir     = 0.0f;
    bool          _hayRafaga     = false;

    bool     _caotico       = false;
    uint8_t  _consecCaotico = 0;
    uint8_t  _consecNormal  = 0;

    bool     _calefactorOn   = false;
    bool     _sensorOk       = false;
    uint32_t _contadorErrores = 0;

    EstadisticasViento _estadisticas;

    // =========================================================================
    // CRC16 Modbus RTU
    // =========================================================================
    static uint16_t crc16Modbus(const uint8_t* data, size_t len) {
        uint16_t crc = 0xFFFF;
        for (size_t i = 0; i < len; i++) {
            crc ^= data[i];
            for (int j = 0; j < 8; j++) {
                if (crc & 1) crc = (crc >> 1) ^ 0xA001;
                else         crc >>= 1;
            }
        }
        return crc;
    }

    // =========================================================================
    // Lectura Modbus (FC 0x03, 5 registros desde 0x0000)
    // =========================================================================
    bool leerModbus() {
        if (!_sc16) return false;

        // Consulta: [addr, FC, regH, regL, countH, countL, crcL, crcH]
        uint8_t consulta[8];
        consulta[0] = _modbusAddr;
        consulta[1] = WIND_MODBUS_FC_READ;
        consulta[2] = 0x00;
        consulta[3] = 0x00;
        consulta[4] = 0x00;
        consulta[5] = 0x05;
        uint16_t crc = crc16Modbus(consulta, 6);
        consulta[6] = (uint8_t)(crc & 0xFF);
        consulta[7] = (uint8_t)(crc >> 8);

        // Vaciar RX por si quedó basura.
        while (_sc16->available() > 0) _sc16->read();

        // Enviar.
        if (_sc16->write(consulta, 8) != 8) return false;

        // Esperar respuesta de 15 bytes:
        // [addr, 0x03, 0x0A, D0..D9, crcL, crcH]
        uint8_t resp[15];
        size_t n = 0;
        uint32_t t0 = millis();
        while (millis() - t0 < WIND_TIMEOUT_MODBUS_MS && n < 15) {
            if (_sc16->available() > 0) resp[n++] = (uint8_t)_sc16->read();
        }
        if (n < 15) return false;

        // Validar addr, FC, len, CRC.
        if (resp[0] != _modbusAddr) return false;
        if (resp[1] != WIND_MODBUS_FC_READ) return false;
        if (resp[2] != 0x0A) return false;
        uint16_t crcRx = (uint16_t)resp[13] | ((uint16_t)resp[14] << 8);
        if (crc16Modbus(resp, 13) != crcRx) return false;

        // Extraer registros (big-endian).
        uint16_t speedMs_x10  = ((uint16_t)resp[3]  << 8) | resp[4];
        uint16_t level        = ((uint16_t)resp[5]  << 8) | resp[6];
        uint16_t speedKmh_x100= ((uint16_t)resp[7]  << 8) | resp[8];
        uint16_t dirDeg_x10   = ((uint16_t)resp[9]  << 8) | resp[10];
        uint16_t bearing      = ((uint16_t)resp[11] << 8) | resp[12];

        (void)speedMs_x10;   // no lo usamos directamente

        // Pasar km/h ×100 → km/h ×10 (la unidad interna).
        uint16_t speedKmh_x10 = (uint16_t)((speedKmh_x100 + 5) / 10);

        // Sanidad: valores fuera de rango → descartar.
        if (speedKmh_x10 > 3000) return false;   // > 300 km/h
        if (dirDeg_x10   > 3600) return false;   // > 360°

        _muestraActual.speed_kmh_x10 = speedKmh_x10;
        _muestraActual.dir_deg_x10   = dirDeg_x10;
        _muestraActual.bearing       = (uint8_t)(bearing & 0x0F);
        _muestraActual.beaufort      = (uint8_t)(level & 0x0F);
        _muestraActual.reservado     = 0;

        _ultimaVel = speedKmh_x10 / 10.0f;
        _ultimaDir = dirDeg_x10   / 10.0f;

        return true;
    }

    // =========================================================================
    // Buffer circular
    // =========================================================================
    void anadirMuestra(const MuestraViento& m) {
        _buffer[_idxMuestra] = m;
        _idxMuestra = (_idxMuestra + 1) % WIND_BUFFER_SIZE;
        if (_muestrasEnBuffer < WIND_BUFFER_SIZE) _muestrasEnBuffer++;
    }

    // Índice del consolidado i-ésimo más reciente (0 = el más reciente).
    uint16_t idxConsolidadoReciente(uint8_t i) const {
        return (_idxConsolidado + WIND_CONSOLIDADOS - 1 - i) % WIND_CONSOLIDADOS;
    }

    // =========================================================================
    // Consolidación (cada 10 s)
    // =========================================================================
    void consolidar() {
        uint16_t n = (uint16_t)(WIND_CONSOLIDADO_MS / WIND_SAMPLE_MS);  // 100
        if (_muestrasEnBuffer < n) n = _muestrasEnBuffer;

        // Sumar velocidad y vector de dirección de las últimas n muestras.
        uint64_t sumVel = 0;
        double sumCos = 0.0, sumSin = 0.0;
        for (uint16_t i = 0; i < n; i++) {
            uint16_t idx = (_idxMuestra + WIND_BUFFER_SIZE - 1 - i) % WIND_BUFFER_SIZE;
            sumVel += _buffer[idx].speed_kmh_x10;
            float angRad = (_buffer[idx].dir_deg_x10 / 10.0f) * (float)DEG_TO_RAD;
            sumCos += cos(angRad);
            sumSin += sin(angRad);
        }

        MuestraViento cons;
        cons.speed_kmh_x10 = (uint16_t)((sumVel + n / 2) / n);
        double C = sumCos / n;
        double S = sumSin / n;
        double mediaRad = atan2(S, C);
        float mediaDeg = (float)(mediaRad * RAD_TO_DEG);
        if (mediaDeg < 0.0f) mediaDeg += 360.0f;
        cons.dir_deg_x10 = (uint16_t)(mediaDeg * 10.0f + 0.5f);
        cons.bearing     = 0;
        cons.beaufort    = 0;
        cons.reservado   = 0;

        _consolidados[_idxConsolidado] = cons;
        _idxConsolidado = (_idxConsolidado + 1) % WIND_CONSOLIDADOS;
        if (_consolidadosEnBuffer < WIND_CONSOLIDADOS) _consolidadosEnBuffer++;

        // Recalcular estadísticas sobre los últimos 6 consolidados (60 s).
        uint8_t nCons = (_consolidadosEnBuffer < 6) ? _consolidadosEnBuffer : 6;
        if (nCons == 0) return;

        uint64_t sumVel2 = 0;
        double sumCos2 = 0.0, sumSin2 = 0.0;
        for (uint8_t i = 0; i < nCons; i++) {
            uint16_t idx = idxConsolidadoReciente(i);
            sumVel2 += _consolidados[idx].speed_kmh_x10;
            float angRad = (_consolidados[idx].dir_deg_x10 / 10.0f) * (float)DEG_TO_RAD;
            sumCos2 += cos(angRad);
            sumSin2 += sin(angRad);
        }
        _estadisticas.velocidadKmh = (sumVel2 / nCons) / 10.0f;

        double C2 = sumCos2 / nCons;
        double S2 = sumSin2 / nCons;
        double R2 = sqrt(C2 * C2 + S2 * S2);
        if (R2 < 0.0001) R2 = 0.0001;   // evitar log(0) en σ
        double mediaRad2 = atan2(S2, C2);
        float mediaDeg2 = (float)(mediaRad2 * RAD_TO_DEG);
        if (mediaDeg2 < 0.0f) mediaDeg2 += 360.0f;
        _estadisticas.direccionMediaDeg = mediaDeg2;

        // σ circular: sqrt(-2 · ln(R))
        double sigmaRad = sqrt(-2.0 * log(R2));
        _estadisticas.desviacionCircularDeg = (float)(sigmaRad * RAD_TO_DEG);

        // Ráfaga: alguna muestra de los últimos 10 s supera el umbral.
        _hayRafaga = false;
        uint16_t nMuestras10s = (uint16_t)(WIND_CONSOLIDADO_MS / WIND_SAMPLE_MS);
        if (_muestrasEnBuffer < nMuestras10s) nMuestras10s = _muestrasEnBuffer;
        for (uint16_t i = 0; i < nMuestras10s; i++) {
            uint16_t idx = (_idxMuestra + WIND_BUFFER_SIZE - 1 - i) % WIND_BUFFER_SIZE;
            if (_buffer[idx].speed_kmh_x10 / 10.0f > WIND_UMBRAL_RAFAGA_KMH) {
                _hayRafaga = true;
                break;
            }
        }
        _estadisticas.rafaga = _hayRafaga;
    }

    // =========================================================================
    // Detección de caótico con histéresis
    // =========================================================================
    void recalcularCaotico() {
        if (_consolidadosEnBuffer < WIND_CONSEC_CAOTICO) return;

        float sigma = _estadisticas.desviacionCircularDeg;

        if (sigma > WIND_UMBRAL_CAOTICO_DEG) {
            _consecCaotico++;
            _consecNormal = 0;
            if (_consecCaotico >= WIND_CONSEC_CAOTICO && !_caotico) {
                _caotico = true;
                Serial.println("VIENTO: direccion CAOTICA (sigma > 45° sostenido)");
            }
        } else if (sigma < WIND_UMBRAL_SALIDA_DEG) {
            _consecNormal++;
            _consecCaotico = 0;
            if (_consecNormal >= WIND_CONSEC_SALIDA && _caotico) {
                _caotico = false;
                Serial.println("VIENTO: direccion NORMAL (sigma < 20° sostenido)");
            }
        }
        // Zona muerta 20°..45°: no cambia el estado.

        _estadisticas.caotico = _caotico;
        _estadisticas.frescos = datosFrescos();
    }
};

#endif // WINDSENSOR_9300_H
