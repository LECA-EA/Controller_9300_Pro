// ============================================================================
// CONTROLLER 9300 ARO/SAT - GESTIÓN DE BRÚJULAS INERCIALES (Brujulas.h)
// Fichero: Brujulas.h
// Versión: 1.0.20
// Autor: EA2EBK
// Fecha: Diciembre 2026
// ============================================================================
// CAMBIOS v1.0.18 - v1.0.19 - v1.0.20
// --------------
//  · Sin cambios funcionales. Sólo actualización de versión para unificar
//    el proyecto v1.0.20.
// ============================================================================
// Hardware: 2× BNO085 en I2C1 (0x4A Azimut, 0x4B Elevación).
//
// USO:
//   CompassManager brujulas;
//   brujulas.begin(&I2C_Sensores, &mutexI2C1, flagsSistema);
//   ...
//   brujulas.leer(flagsSistema);          // actualiza azimutActual y elevActual
//   brujulas.aplicarFallbackEncoders(     // si algún BNO falla
//       posEjeM3, posEjeM4,
//       cuentasPorVueltaM3, cuentasPorVueltaM4,
//       flagsSistema);
//
// COMPORTAMIENTO:
//  - Azimut: SH2_ROTATION_VECTOR (usa magnetómetro → norte absoluto).
//  - Elevación: SH2_GAME_ROTATION_VECTOR (solo giroscopio + acelerómetro,
//    sin magnetómetro → no le afectan las interferencias magnéticas).
//  - Si un BNO085 no responde en begin() → se marca el flag de error y
//    se intenta el fallback en cada ciclo.
//  - El fallback usa las posiciones de los encoders de eje M3/M4. El
//    llamante pasa las posiciones y las cuentas por vuelta; el manager
//    no conoce ni depende de Encoders.h.
//
// THREAD-SAFETY:
//  - Todos los accesos al bus I2C se hacen bajo el mutex que se pasa en
//    begin(). Si se pasa nullptr, el llamante es responsable de proteger.
// ============================================================================

#ifndef BRUJULAS_9300_H
#define BRUJULAS_9300_H

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <Adafruit_BNO08x.h>
#include "Protocolo9300.h"     // Para FLAG_BNO_AZ_ERROR / FLAG_BNO_EL_ERROR
#include "Antenas.h"           // Solo por si Protocolo9300.h no lo incluye

class CompassManager {
public:
    // Valores de orientación actuales. Actualizados por leer().
    float azimutActual    = 0.0f;   // 0.0 .. 360.0°
    float elevacionActual = 0.0f;   // 0.0 .. 180.0°

    // Estado de los sensores.
    bool bnoAzOk = false;
    bool bnoElOk = false;

    CompassManager() : _bnoAz(-1), _bnoEl(-1) {}

    // Inicializa los 2 BNO085 en el bus indicado.
    // Actualiza flagsSistema marcando / limpiando los flags de error.
    void begin(TwoWire* wire, SemaphoreHandle_t* mutex, uint64_t& flagsSistema) {
        _wire  = wire;
        _mutex = mutex;

        if (!_wire) {
            bnoAzOk = false;
            bnoElOk = false;
            flagsSistema |= (FLAG_BNO_AZ_ERROR | FLAG_BNO_EL_ERROR);
            return;
        }

        lock();
        bool okAz = _bnoAz.begin_I2C(I2C_ADDR_BNO_AZ, _wire);
        if (okAz) {
            _bnoAz.enableReport(SH2_ROTATION_VECTOR, 50000);  // 20 Hz
        }
        bool okEl = _bnoEl.begin_I2C(I2C_ADDR_BNO_EL, _wire);
        if (okEl) {
            _bnoEl.enableReport(SH2_GAME_ROTATION_VECTOR, 50000);
        }
        unlock();

        bnoAzOk = okAz;
        bnoElOk = okEl;

        if (bnoAzOk) flagsSistema &= ~FLAG_BNO_AZ_ERROR;
        else         flagsSistema |=  FLAG_BNO_AZ_ERROR;
        if (bnoElOk) flagsSistema &= ~FLAG_BNO_EL_ERROR;
        else         flagsSistema |=  FLAG_BNO_EL_ERROR;
    }

    // Lee los sensores y actualiza azimutActual / elevacionActual.
    // Los flags de error se actualizan solo en begin() y en
    // aplicarFallbackEncoders(); aquí solo se leen los sensores.
    // Llamar periódicamente (típicamente desde tareaSensores).
    void leer() {
        if (!_wire) return;

        sh2_SensorValue_t sensorValue;

        lock();
        bool hayAz = bnoAzOk && _bnoAz.getSensorEvent(&sensorValue);
        if (hayAz && sensorValue.sensorId == SH2_ROTATION_VECTOR) {
            float qw = sensorValue.un.rotationVector.real;
            float qx = sensorValue.un.rotationVector.i;
            float qy = sensorValue.un.rotationVector.j;
            float qz = sensorValue.un.rotationVector.k;
            float yaw = atan2f(2.0f * (qw * qz + qx * qy),
                               1.0f - 2.0f * (qy * qy + qz * qz));
            azimutActual = fmodf(yaw * 180.0f / PI + 360.0f, 360.0f);
        }

        bool hayEl = bnoElOk && _bnoEl.getSensorEvent(&sensorValue);
        if (hayEl && sensorValue.sensorId == SH2_GAME_ROTATION_VECTOR) {
            float qw = sensorValue.un.rotationVector.real;
            float qx = sensorValue.un.rotationVector.i;
            float qy = sensorValue.un.rotationVector.j;
            float qz = sensorValue.un.rotationVector.k;
            float pitch = asinf(constrain(2.0f * (qw * qy - qz * qx), -1.0f, 1.0f));
            elevacionActual = pitch * 180.0f / PI;
            if (elevacionActual < 0.0f) elevacionActual += 180.0f;
        }
        unlock();
    }

    // Aplica el fallback a los encoders de eje M3/M4 para los BNO que
    // hayan fallado. Los parámetros son:
    //   posM3        : posición actual del encoder de eje M3 (cuentas)
    //   posM4        : posición actual del encoder de eje M4 (cuentas)
    //   cuentasM3    : cuentas por vuelta del encoder de eje M3
    //   cuentasM4    : cuentas por vuelta del encoder de eje M4
    //   flagsSistema : para marcar / limpiar los flags de error
    //
    // Si el encoder correspondiente no está disponible (cuentas == 0),
    // no se modifica el valor actual.
    void aplicarFallbackEncoders(int64_t posM3, int64_t posM4,
                                  uint32_t cuentasM3, uint32_t cuentasM4,
                                  uint64_t& flagsSistema) {
        if (!bnoAzOk) {
            flagsSistema |= FLAG_BNO_AZ_ERROR;
            if (cuentasM3 > 0) {
                float grados = ((float)posM3 / (float)cuentasM3) * 360.0f;
                azimutActual = fmodf(grados + 360.0f, 360.0f);
            }
        }
        if (!bnoElOk) {
            flagsSistema |= FLAG_BNO_EL_ERROR;
            if (cuentasM4 > 0) {
                float grados = ((float)posM4 / (float)cuentasM4) * 360.0f;
                elevacionActual = constrain(grados, 0.0f, 180.0f);
            }
        }
    }

    // ¿Están operativos los dos BNO085?
    bool ambosOk() const { return bnoAzOk && bnoElOk; }

    // ¿Alguno de los dos está en fallback?
    bool enFallback() const { return !bnoAzOk || !bnoElOk; }

    // Libera los recursos (no apaga los chips).
    void end() {
        lock();
        if (bnoAzOk) _bnoAz.enableReport(SH2_ROTATION_VECTOR, 0);
        if (bnoElOk) _bnoEl.enableReport(SH2_GAME_ROTATION_VECTOR, 0);
        unlock();
        _wire = nullptr;
        _mutex = nullptr;
    }

private:
    Adafruit_BNO08x _bnoAz;
    Adafruit_BNO08x _bnoEl;
    TwoWire*           _wire  = nullptr;
    SemaphoreHandle_t* _mutex = nullptr;

    void lock() {
        if (_mutex) xSemaphoreTake(*_mutex, portMAX_DELAY);
    }
    void unlock() {
        if (_mutex) xSemaphoreGive(*_mutex);
    }
};

#endif // BRUJULAS_9300_H
