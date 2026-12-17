// ============================================================================
// CONTROLLER 9300 ARO/SAT - FINALES DE CARRERA (FinCarrera.h)
// Fichero: FinCarrera.h
// Versión: 1.0.20
// Autor: EA2EBK
// Fecha: Diciembre 2026
// ============================================================================
// CAMBIOS v1.0.18 - v1.0.19 - v1.0.20
// --------------
//  · Sin cambios funcionales. Sólo actualización de versión para unificar
//    el proyecto v1.0.20.
// ============================================================================
// Hardware: 12 finales de carrera vía 2× MCP23017 (I2C 0x20 y 0x21).
//
// DISTRIBUCIÓN (según v1.0.16, la que funciona):
//   MCP#1 puerto B (0x20):
//     GPB0..GPB3: FC C1 (muelle izq, puente izq, puente der, muelle der)
//     GPB4..GPB7: FC C2 (muelle izq, puente izq, puente der, muelle der)
//     GPB6:       FC M3 (según v1.0.16; ver nota abajo)
//   MCP#2 puerto B (0x21):
//     GPB0..GPB3: FC M4 (muelle inf, puente inf, puente sup, muelle sup)
//     GPB4..GPB7: reserva (FC opcionales de M3 según docs)
//
// NOTA SOBRE M3:
//   v1.0.16 lee el FC de M3 con (fc1 & 0x40) == 0, que es el bit 6 de
//   MCP#1. Ese bit es también parte del mask de C2 (0xF0). Es decir, un
//   FC de C2 activaría tanto la parada por C2 como la parada por M3.
//   Puede ser un bug de v1.0.16 o que el cableado real use GPB6 para M3
//   (no para C2). Se mantiene la lógica de v1.0.16 para no romper el
//   hardware existente. Si verificas el cableado y quieres separarlos,
//   redefine FC_MASK_M3_MCP1 y FC_MASK_C2_MCP1 desde el .ino.
//
// LÓGICA:
//   Los FC son INPUT_PULLUP, normalmente cerrados a GND cuando se
//   activan. Es decir:
//     - Sin FC activo → todos los bits del mask a 1
//     - FC activo    → al menos un bit del mask a 0
//
// THREAD-SAFETY:
//   - Los accesos al bus I2C se hacen bajo el mutex pasado en begin().
//   - Los accesos a las variables de estado (fcC1, fcActivo...) se hacen
//     desde una sola tarea (tareaFinalesCarrera), no necesitan mutex.
// ============================================================================

#ifndef FINCARRERA_9300_H
#define FINCARRERA_9300_H

#include <Arduino.h>
#include <Wire.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "Protocolo9300.h"

// ============================================================================
// CONSTANTES DEL MCP23017
// ============================================================================
#ifndef FC_MCP1_ADDR
#define FC_MCP1_ADDR        0x20
#endif
#ifndef FC_MCP2_ADDR
#define FC_MCP2_ADDR        0x21
#endif

#define FC_MCP_IODIRB       0x01   // Dirección puerto B
#define FC_MCP_GPPUB        0x0D   // Pull-ups puerto B
#define FC_MCP_IOCON        0x0A   // Configuración
#define FC_MCP_GPIOB        0x13   // Lectura / escritura puerto B

// ============================================================================
// MASKS DE FINALES DE CARRERA
// ============================================================================
// Cada mask indica qué bits del puerto B corresponden a un motor.
// Un motor tiene FC activo si CUALQUIER bit del mask está a 0.
// Un motor NO tiene FC activo si TODOS los bits del mask están a 1.
//
// Sobreescribibles desde el .ino con #define antes del #include.
// Los valores por defecto coinciden con v1.0.16.
#ifndef FC_MASK_C1_MCP1
#define FC_MASK_C1_MCP1     0x0F   // GPB0..GPB3
#endif
#ifndef FC_MASK_C2_MCP1
#define FC_MASK_C2_MCP1     0xF0   // GPB4..GPB7
#endif
#ifndef FC_MASK_M3_MCP1
#define FC_MASK_M3_MCP1     0x40   // GPB6 (comparte bit con C2, ver nota)
#endif
#ifndef FC_MASK_M4_MCP2
#define FC_MASK_M4_MCP2     0x0F   // GPB0..GPB3
#endif

// ============================================================================
// CLASE LIMIT SWITCH MANAGER
// ============================================================================
class LimitSwitchManager {
public:
    // Estado actual de los finales de carrera.
    bool fcC1 = false;      // Algún FC de C1 activo
    bool fcC2 = false;      // Algún FC de C2 activo
    bool fcM3 = false;      // FC de M3 activo
    bool fcM4 = false;      // Algún FC de M4 activo
    bool algunoActivo = false;  // OR de los 4 anteriores

    // Bytes crudos de los puertos B (para diagnóstico)
    uint8_t rawMCP1 = 0xFF;
    uint8_t rawMCP2 = 0xFF;

    // Habilitación individual por motor. Si fcHabilitado[i] es false,
    // los FC de ese motor se ignoran (útil cuando un FC no está cableado
    // o se ha puenteado para hacer pruebas).
    bool fcHabilitado[4] = { true, true, true, true };

    // Inicializa el manager. Configura los puertos B de los 2 MCP como
    // entradas con pull-ups (idempotente: si el .ino ya lo ha hecho,
    // volver a hacerlo no rompe nada).
    //   wire   : bus I2C al que están conectados los MCP (Wire1 en Esclavo)
    //   mutex  : mutex del bus I2C (mutexI2C2 en Esclavo)
    //   flags  : para marcar/limpiar FLAG_FC_* al arrancar
    void begin(TwoWire* wire, SemaphoreHandle_t* mutex, uint64_t& flagsSistema) {
        _wire  = wire;
        _mutex = mutex;
        if (!_wire) {
            flagsSistema |= FLAG_FC_ACTIVO;
            return;
        }

        lock();
        // Puerto B como entrada con pull-up en ambos MCP.
        for (uint8_t addr : {FC_MCP1_ADDR, FC_MCP2_ADDR}) {
            mcpWriteReg(addr, FC_MCP_IOCON, 0x44);   // IOCON: BANK=0, MIRROR=0
            mcpWriteReg(addr, FC_MCP_IODIRB, 0xFF);  // Todo entradas
            mcpWriteReg(addr, FC_MCP_GPPUB,  0xFF);  // Pull-ups activos
        }
        unlock();

        // Primera lectura para inicializar el estado.
        leer(flagsSistema);
    }

    // Lee los 2 MCP, actualiza el estado interno y los flags.
    // Llamar periódicamente (cada 20 ms desde tareaFinalesCarrera).
    void leer(uint64_t& flagsSistema) {
        if (!_wire) return;

        lock();
        rawMCP1 = mcpReadReg(FC_MCP1_ADDR, FC_MCP_GPIOB);
        rawMCP2 = mcpReadReg(FC_MCP2_ADDR, FC_MCP_GPIOB);
        unlock();

        fcC1 = fcHabilitado[0] && ((rawMCP1 & FC_MASK_C1_MCP1) != FC_MASK_C1_MCP1);
        fcC2 = fcHabilitado[1] && ((rawMCP1 & FC_MASK_C2_MCP1) != FC_MASK_C2_MCP1);
        fcM3 = fcHabilitado[2] && ((rawMCP1 & FC_MASK_M3_MCP1) == 0);
        fcM4 = fcHabilitado[3] && ((rawMCP2 & FC_MASK_M4_MCP2) != FC_MASK_M4_MCP2);

        algunoActivo = fcC1 || fcC2 || fcM3 || fcM4;

        if (algunoActivo) flagsSistema |=  FLAG_FC_ACTIVO;
        else              flagsSistema &= ~FLAG_FC_ACTIVO;
    }

    // ¿Hay algún FC activo?
    bool hayFC() const { return algunoActivo; }

    // Devuelve true si el motor indicado (1..4) tiene algún FC activo.
    bool fcDeMotor(uint8_t motorId) const {
        switch (motorId) {
            case 1: return fcC1;
            case 2: return fcC2;
            case 3: return fcM3;
            case 4: return fcM4;
            default: return false;
        }
    }

    // Habilita o deshabilita los FC de un motor. Actualiza el flag
    // FLAG_FC_*_DEG en consecuencia.
    void setHabilitado(uint8_t motorId, bool hab, uint64_t& flagsSistema) {
        if (motorId < 1 || motorId > 4) return;
        fcHabilitado[motorId - 1] = hab;
        aplicarFlags(flagsSistema);
    }

    // ¿Está habilitado el FC del motor indicado?
    bool estaHabilitado(uint8_t motorId) const {
        if (motorId < 1 || motorId > 4) return false;
        return fcHabilitado[motorId - 1];
    }

    // Sincroniza los flags FLAG_FC_*_DEG con el estado de fcHabilitado[].
    // Llamar tras setHabilitado() o tras cargar la configuración.
    void aplicarFlags(uint64_t& flagsSistema) {
        for (int i = 0; i < 4; i++) {
            uint64_t flag = FLAG_FC_C1_DEG << i;
            if (!fcHabilitado[i]) flagsSistema |=  flag;
            else                  flagsSistema &= ~flag;
        }
    }

    // Número de FCs activos (0..4). Útil para diagnóstico.
    uint8_t numFCsActivos() const {
        return (uint8_t)fcC1 + (uint8_t)fcC2 + (uint8_t)fcM3 + (uint8_t)fcM4;
    }

private:
    TwoWire*           _wire  = nullptr;
    SemaphoreHandle_t* _mutex = nullptr;

    void lock()   { if (_mutex) xSemaphoreTake(*_mutex, portMAX_DELAY); }
    void unlock() { if (_mutex) xSemaphoreGive(*_mutex); }

    void mcpWriteReg(uint8_t addr, uint8_t reg, uint8_t val) {
        _wire->beginTransmission(addr);
        _wire->write(reg);
        _wire->write(val);
        _wire->endTransmission();
    }

    uint8_t mcpReadReg(uint8_t addr, uint8_t reg) {
        _wire->beginTransmission(addr);
        _wire->write(reg);
        _wire->endTransmission(false);
        _wire->requestFrom((uint8_t)addr, (uint8_t)1);
        return _wire->available() ? _wire->read() : 0xFF;
    }
};

#endif // FINCARRERA_9300_H
