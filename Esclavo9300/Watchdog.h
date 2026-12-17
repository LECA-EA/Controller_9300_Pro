// ============================================================================
// CONTROLLER 9300 ARO/SAT - WATCHDOGS (Watchdog.h)
// Fichero: Watchdog.h
// Versión: 1.0.20
// Autor: EA2EBK
// Fecha: Diciembre 2026
// ============================================================================
// CAMBIOS v1.0.18 - v1.0.19 - v1.0.20
// --------------
//  · Sin cambios funcionales. Sólo actualización de versión para unificar
//    el proyecto v1.0.20.
// ============================================================================
// Gestiona los DOS watchdogs del sistema:
//
//   1. Task WDT (ESP-IDF):
//      - Reinicia el ESP32 si una tarea no llama a alimentarTareaWDT()
//        en WDT_TIMEOUT_S segundos.
//      - Una sola instancia global (ESP-IDF solo tiene uno).
//      - Usa la API nueva de ESP-IDF 5.x:
//          esp_task_wdt_init(esp_task_wdt_config_t*)
//          esp_task_wdt_reconfigure(esp_task_wdt_config_t*)
//        Con ESP32 core 3.x es obligatorio; con core 2.x no compila.
//        Se deja un #if por si alguien vuelve al core 2.x.
//
//   2. Watchdog de enlace:
//      - Detecta cuándo el otro nodo lleva demasiado tiempo sin enviar
//        paquetes.
//      - El Maestro configura TIMEOUT_ENLACE_MS = 10 000 ms (no hay prisa:
//        el Esclavo puede tardar en arrancar o reiniciarse).
//      - El Esclavo configura TIMEOUT_ENLACE_MS = 2 500 ms (más ágil: si
//        el Maestro se cuelga, hay que parar los motores cuanto antes).
//      - Si la caída se prolonga más de TIMEOUT_PARKING_ENLACE_MS (60 s),
//        el parking se activa con motivo "enlace".
//
// USO:
//   WatchdogManager wdt;
//   wdt.begin(WDT_TIMEOUT_S, TIMEOUT_ENLACE_MS, TIMEOUT_PARKING_ENLACE_MS);
//   ...
//   wdt.resetEnlace();       // cuando llega un paquete válido
//   wdt.alimentarTareaWDT(); // al final de cada iteración de cada tarea
//   if (wdt.enlaceCaido()) { ... }
//   if (wdt.tiempoCaidoMs() > 60000) { activar parking }
// ============================================================================

#ifndef WATCHDOG_9300_H
#define WATCHDOG_9300_H

#include <Arduino.h>
#include <esp_task_wdt.h>
#include "Protocolo9300.h"     // FLAG_WATCHDOG

// ============================================================================
// CONSTANTES POR DEFECTO
// ============================================================================
#ifndef WDT_TIMEOUT_S_DEFECTO
#define WDT_TIMEOUT_S_DEFECTO             10      // 10 s para el Task WDT
#endif
#ifndef TIMEOUT_ENLACE_MS_DEFECTO
#define TIMEOUT_ENLACE_MS_DEFECTO         2500    // 2.5 s (Esclavo)
#endif
#ifndef TIMEOUT_PARKING_ENLACE_MS_DEFECTO
#define TIMEOUT_PARKING_ENLACE_MS_DEFECTO 60000   // 60 s → parking
#endif

// ============================================================================
// CLASE WATCHDOG MANAGER
// ============================================================================
class WatchdogManager {
public:
    // Inicializa el Task WDT y los timeouts de enlace.
    // Devuelve true si el Task WDT se ha configurado correctamente.
    bool begin(uint32_t wdtTimeoutS      = WDT_TIMEOUT_S_DEFECTO,
               uint32_t timeoutEnlaceMs  = TIMEOUT_ENLACE_MS_DEFECTO,
               uint32_t timeoutParkingMs = TIMEOUT_PARKING_ENLACE_MS_DEFECTO) {
        _wdtTimeoutS      = wdtTimeoutS;
        _timeoutEnlaceMs  = timeoutEnlaceMs;
        _timeoutParkingMs = timeoutParkingMs;
        _ultimoPaqueteMs  = millis();

        // API nueva de ESP-IDF 5.x (core 3.x). En core 2.x no existe
        // esp_task_wdt_config_t, así que se usa la API antigua.
        #if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
            esp_task_wdt_config_t cfg = {
                .timeout_ms     = _wdtTimeoutS * 1000,
                .idle_core_mask = (1 << portNUM_PROCESSORS) - 1,
                .trigger_panic  = true,
            };
            esp_err_t err = esp_task_wdt_init(&cfg);
            if (err == ESP_ERR_INVALID_STATE) {
                // Ya estaba inicializado por el core: reconfigurar.
                err = esp_task_wdt_reconfigure(&cfg);
            }
            return (err == ESP_OK);
        #else
            esp_err_t err = esp_task_wdt_init(_wdtTimeoutS, true);
            return (err == ESP_OK);
        #endif
    }

    // ---------------------------------------------------------------
    // Task WDT
    // ---------------------------------------------------------------
    // Alimenta el Task WDT. Llamar al final de cada iteración de cada
    // tarea de primer nivel y dentro de bucles largos (generarPaso, etc.).
    void alimentarTareaWDT() {
        esp_task_wdt_reset();
    }

    // ---------------------------------------------------------------
    // Watchdog de enlace
    // ---------------------------------------------------------------
    // Reinicia el contador del watchdog de enlace. Llamar cada vez que
    // se reciba un paquete válido del otro nodo.
    void resetEnlace() {
        _ultimoPaqueteMs = millis();
    }

    // ¿Ha pasado _timeoutEnlaceMs desde el último paquete?
    bool enlaceCaido() const {
        return (millis() - _ultimoPaqueteMs) > _timeoutEnlaceMs;
    }

    // Tiempo (ms) desde el último paquete válido.
    uint32_t tiempoDesdeUltimoPaquete() const {
        return (uint32_t)(millis() - _ultimoPaqueteMs);
    }

    // Tiempo (ms) que lleva caído el enlace. 0 si no está caído.
    // Es lo que usa el Parking para decidir cuándo activarse por enlace.
    uint32_t tiempoCaidoMs() const {
        uint32_t t = tiempoDesdeUltimoPaquete();
        return (t > _timeoutEnlaceMs) ? (t - _timeoutEnlaceMs) : 0;
    }

    // ¿La caída supera el umbral de parking por enlace (60 s)?
    bool debeParkingPorEnlace() const {
        return tiempoCaidoMs() >= _timeoutParkingMs;
    }

    // Actualiza FLAG_WATCHDOG según el estado del enlace.
    // Llamar desde la tarea de comunicaciones o desde tareaSensores.
    void actualizarFlag(uint64_t& flagsSistema) const {
        if (enlaceCaido()) flagsSistema |=  FLAG_WATCHDOG;
        else               flagsSistema &= ~FLAG_WATCHDOG;
    }

    // ---------------------------------------------------------------
    // Getters de configuración
    // ---------------------------------------------------------------
    uint32_t timeoutEnlaceMs()  const { return _timeoutEnlaceMs; }
    uint32_t timeoutParkingMs() const { return _timeoutParkingMs; }
    uint32_t wdtTimeoutS()      const { return _wdtTimeoutS; }

    // Cambia el timeout de enlace en caliente (rara vez necesario; puede
    // ser útil en pruebas).
    void setTimeoutEnlace(uint32_t ms) {
        if (ms >= 500) _timeoutEnlaceMs = ms;
    }

private:
    uint32_t      _wdtTimeoutS      = WDT_TIMEOUT_S_DEFECTO;
    uint32_t      _timeoutEnlaceMs  = TIMEOUT_ENLACE_MS_DEFECTO;
    uint32_t      _timeoutParkingMs = TIMEOUT_PARKING_ENLACE_MS_DEFECTO;
    volatile unsigned long _ultimoPaqueteMs = 0;
};

#endif // WATCHDOG_9300_H
