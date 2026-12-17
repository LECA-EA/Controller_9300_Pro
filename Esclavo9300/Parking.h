// ============================================================================
// CONTROLLER 9300 ARO/SAT - MÁQUINA DE PARKING (Parking.h)
// Fichero: Parking.h
// Versión: 1.0.20
// Autor: EA2EBK
// Fecha: Diciembre 2026
// ============================================================================
// CAMBIOS v1.0.18 - v1.0.19 - v1.0.20
// --------------
//  · Sin cambios funcionales. Sólo actualización de versión para unificar
//    el proyecto v1.0.20.
// ============================================================================
// Máquina de estados del parking de antenas por viento y pérdida de enlace.
//
// ESTADOS:
//   PARKING_IDLE      : operación normal, sin bloquear comandos.
//   PARKING_ACTIVO    : parking por viento > umbral o por pérdida de enlace.
//   PARKING_FORZADO   : parking forzado por el operador (ignora umbrales).
//
// MOTIVOS (por qué se ha activado el parking):
//   MOTIVO_NADA     (0) : sin motivo (IDLE).
//   MOTIVO_VIENTO   (1) : viento > umbral de parking sostenido.
//   MOTIVO_ENLACE   (2) : pérdida de enlace > timeout de parking (60 s).
//   MOTIVO_FORZADO  (3) : forzado por el operador.
//
// MODOS (qué hace el parking mientras está activo):
//   MODO_SEGUIR_VIENTO : azimut = dirección del viento, elevación = 0°.
//   MODO_FIJAR_CERO    : azimut = 0°, elevación = 0°.
//
// LÓGICA (Opción C):
//   - Viento > 60 km/h sostenido 1 min → ACTIVO/VIENTO.
//   - Dentro de ACTIVO/VIENTO:
//       · viento caótico  → FIJAR_CERO
//       · viento estable  → SEGUIR_VIENTO (con tolerancia 15°)
//   - Viento < 30 km/h sostenido 2 min → IDLE.
//   - Pérdida de enlace > 60 s → ACTIVO/ENLACE con FIJAR_CERO.
//   - Enlace restaurado → si el viento sigue alto, ACTIVO/VIENTO; si no, IDLE.
//   - Forzado (toggle) → FORZADO con FIJAR_CERO hasta desforce.
//   - Elevación siempre 0° durante cualquier parking.
//
// USO:
//   ParkingManager parking;
//   parking.begin(60, 30, 15);
//   ...
//   ParkingAccion acc = parking.actualizar(
//       viento_kmh, viento_caotico,
//       wdt.enlaceCaido(), wdt.tiempoCaidoMs(),
//       azimutActual, elevacionActual);
//   if (acc.pararMotores)     detenerMotores();
//   if (acc.moverAzimut)      moverAzimutGrados(acc.azimutObjetivo);
//   if (acc.moverElevacion)   moverElevacionGrados(acc.elevacionObjetivo);
//   // En procesarComando: if (acc.bloquearComandos) rechazar CMD_MOVER_*
// ============================================================================

#ifndef PARKING_9300_H
#define PARKING_9300_H

#include <Arduino.h>
#include "Protocolo9300.h"     // FLAG_PARKING_*, FLAG_WIND_*
#include "Watchdog.h"

// ============================================================================
// ENUMS PÚBLICOS
// ============================================================================
enum EstadoParking : uint8_t {
    PARKING_IDLE    = 0,
    PARKING_ACTIVO  = 1,
    PARKING_FORZADO = 2
};

enum MotivoParking : uint8_t {
    MOTIVO_NADA    = 0,
    MOTIVO_VIENTO  = 1,
    MOTIVO_ENLACE  = 2,
    MOTIVO_FORZADO = 3
};

enum ModoParking : uint8_t {
    MODO_NINGUNO        = 0,
    MODO_SEGUIR_VIENTO  = 1,
    MODO_FIJAR_CERO     = 2
};

// Acción que el .ino debe ejecutar en el ciclo actual.
struct ParkingAccion {
    bool  moverAzimut     = false;
    bool  moverElevacion  = false;
    bool  pararMotores    = false;
    bool  bloquearComandos = false;
    float azimutObjetivo  = 0.0f;
    float elevacionObjetivo = 0.0f;
};

// ============================================================================
// CLASE PARKING MANAGER
// ============================================================================
class ParkingManager {
public:
    // Umbrales por defecto (sobreescribibles desde begin()).
    static constexpr float    UMBRAL_PARKING_KMH   = 60.0f;
    static constexpr float    UMBRAL_DESPARKING_KMH = 30.0f;
    static constexpr float    TOLERANCIA_DEG       = 15.0f;
    static constexpr uint32_t TIEMPO_SOSTENIDO_PARKING_MS   = 60000UL;   // 1 min
    static constexpr uint32_t TIEMPO_SOSTENIDO_DESPARKING_MS = 120000UL; // 2 min
    static constexpr float    UMBRAL_CERO_GRADOS   = 2.0f;   // banda muerta

    ParkingManager() {}

    // Configura los umbrales. Todos los valores se acotan a rangos seguros.
    void begin(float umbralParkingKmh   = UMBRAL_PARKING_KMH,
               float umbralDesparkingKmh = UMBRAL_DESPARKING_KMH,
               float toleranciaDeg        = TOLERANCIA_DEG) {
        setUmbrales(umbralParkingKmh, umbralDesparkingKmh, toleranciaDeg);
        _estado        = PARKING_IDLE;
        _motivo        = MOTIVO_NADA;
        _modo          = MODO_NINGUNO;
        _tInicioVientoAlto = 0;
        _tInicioVientoBajo = 0;
    }

    // Cambia los umbrales en caliente. Los valores se acotan a rangos seguros:
    //   parking:    10..150 km/h
    //   desparking: 5..(parking - 5) km/h
    //   tolerancia: 5..45°
    void setUmbrales(float umbralParkingKmh, float umbralDesparkingKmh,
                     float toleranciaDeg) {
        if (umbralParkingKmh < 10.0f)  umbralParkingKmh = 10.0f;
        if (umbralParkingKmh > 150.0f) umbralParkingKmh = 150.0f;
        if (umbralDesparkingKmh < 5.0f) umbralDesparkingKmh = 5.0f;
        if (umbralDesparkingKmh > umbralParkingKmh - 5.0f)
            umbralDesparkingKmh = umbralParkingKmh - 5.0f;
        if (toleranciaDeg < 5.0f)  toleranciaDeg = 5.0f;
        if (toleranciaDeg > 45.0f) toleranciaDeg = 45.0f;

        _umbralParkingKmh   = umbralParkingKmh;
        _umbralDesparkingKmh = umbralDesparkingKmh;
        _toleranciaDeg      = toleranciaDeg;
    }

    // Llamar desde tareaParking (cada 500 ms).
    // Devuelve las acciones que el .ino debe ejecutar en este ciclo.
    //
    //   vientoKmh        : velocidad media de los últimos 60 s (ya filtrada)
    //   vientoCaotico    : ya viene con histéresis (45°/20° / 2 min) desde
    //                      WindSensorManager
    //   enlaceCaido      : WatchdogManager.enlaceCaido()
    //   tiempoCaidoMs    : WatchdogManager.tiempoCaidoMs()
    //   azimutActual     : ángulo real de la antena (0..360°)
    //   elevacionActual  : ángulo real de la antena (0..180°)
    ParkingAccion actualizar(float vientoKmh, bool vientoCaotico,
                             bool enlaceCaido, uint32_t tiempoCaidoMs,
                             float azimutActual, float elevacionActual) {
        ParkingAccion acc;
        unsigned long ahora = millis();

        // ---------------------------------------------------------------
        // 1. Actualizar timers de viento (sostenido alto / bajo)
        // ---------------------------------------------------------------
        if (vientoKmh >= _umbralParkingKmh) {
            if (_tInicioVientoAlto == 0) _tInicioVientoAlto = ahora;
            _tInicioVientoBajo = 0;
        } else if (vientoKmh <= _umbralDesparkingKmh) {
            _tInicioVientoAlto = 0;
            if (_tInicioVientoBajo == 0) _tInicioVientoBajo = ahora;
        } else {
            // Entre 30 y 60: no es ni alto ni bajo sostenido.
            _tInicioVientoAlto = 0;
            _tInicioVientoBajo = 0;
        }

        // ---------------------------------------------------------------
        // 2. Transiciones de estado
        // ---------------------------------------------------------------
        switch (_estado) {
            case PARKING_IDLE: {
                // ¿Entrar en parking por viento sostenido?
                if (_tInicioVientoAlto != 0 &&
                    (ahora - _tInicioVientoAlto) >= TIEMPO_SOSTENIDO_PARKING_MS) {
                    entrarParking(MOTIVO_VIENTO, acc);
                    break;
                }
                // ¿Entrar en parking por pérdida de enlace prolongada?
                if (enlaceCaido &&
                    tiempoCaidoMs >= WatchdogManager_TIMEOUT_PARKING_MS()) {
                    entrarParking(MOTIVO_ENLACE, acc);
                    break;
                }
                break;
            }

            case PARKING_ACTIVO: {
                // ¿Salir por viento bajo sostenido?
                if (_motivo == MOTIVO_VIENTO && _tInicioVientoBajo != 0 &&
                    (ahora - _tInicioVientoBajo) >= TIEMPO_SOSTENIDO_DESPARKING_MS) {
                    salirParking();
                    break;
                }
                // ¿Salir por enlace restaurado?
                if (_motivo == MOTIVO_ENLACE && !enlaceCaido) {
                    // Si el viento sigue alto, pasar a ACTIVO/VIENTO.
                    if (_tInicioVientoAlto != 0 &&
                        (ahora - _tInicioVientoAlto) >= TIEMPO_SOSTENIDO_PARKING_MS) {
                        _motivo = MOTIVO_VIENTO;
                    } else {
                        salirParking();
                        break;
                    }
                }
                break;
            }

            case PARKING_FORZADO:
                // Solo sale por toggle / desforce. Nada que hacer aquí.
                break;
        }

        // ---------------------------------------------------------------
        // 3. Decidir modo dentro del parking
        // ---------------------------------------------------------------
        if (_estado == PARKING_IDLE) {
            _modo = MODO_NINGUNO;
        } else if (_estado == PARKING_FORZADO || _motivo == MOTIVO_ENLACE) {
            // Forzado o enlace caído: no hay datos fiables de viento → 0,0.
            _modo = MODO_FIJAR_CERO;
        } else if (_motivo == MOTIVO_VIENTO) {
            // Dentro del parking por viento:
            //   - caótico → 0,0
            //   - estable → seguir el viento
            _modo = vientoCaotico ? MODO_FIJAR_CERO : MODO_SEGUIR_VIENTO;
        }

        // ---------------------------------------------------------------
        // 4. Calcular acciones
        // ---------------------------------------------------------------
        if (_estado == PARKING_IDLE) {
            acc.bloquearComandos = false;
            // No tocamos motores: el .ino sigue ejecutando los comandos
            // del Maestro normalmente.
            return acc;
        }

        acc.bloquearComandos = true;

        // En la primera entrada al parking, parar los motores en curso.
        if (_primeraEntrada) {
            acc.pararMotores = true;
            _primeraEntrada = false;
        }

        if (_modo == MODO_FIJAR_CERO) {
            // Azimut: mover a 0 si no está ya.
            float diffAz = fabsf(azimutActual);
            if (diffAz > 180.0f) diffAz = 360.0f - diffAz;   // circular
            if (diffAz > UMBRAL_CERO_GRADOS) {
                acc.moverAzimut    = true;
                acc.azimutObjetivo = 0.0f;
            }
            // Elevación: siempre a 0.
            if (elevacionActual > UMBRAL_CERO_GRADOS) {
                acc.moverElevacion    = true;
                acc.elevacionObjetivo = 0.0f;
            }
        } else if (_modo == MODO_SEGUIR_VIENTO) {
            // Azimut: apuntar a la dirección del viento si la diferencia
            // supera la tolerancia.
            float dif = diferenciaCircular(azimutActual, vientoKmh); // OJO: ver abajo
            // (realmente usamos la dirección del viento, no la velocidad;
            //  el .ino pasa `direccionVientoDeg` como parámetro extra, ver
            //  sobrecarga más abajo. Este bloque queda como referencia.)
            (void)dif;
        }

        return acc;
    }

    // Sobrecarga de actualizar() que recibe también la dirección del viento.
    // Es la que debe usar el .ino: la dirección del viento es independiente
    // de la velocidad, y se necesita para SEGUIR_VIENTO.
    ParkingAccion actualizar(float vientoKmh, float direccionVientoDeg,
                             bool vientoCaotico,
                             bool enlaceCaido, uint32_t tiempoCaidoMs,
                             float azimutActual, float elevacionActual) {
        ParkingAccion acc;
        unsigned long ahora = millis();

        // ---- 1. Timers de viento ----
        if (vientoKmh >= _umbralParkingKmh) {
            if (_tInicioVientoAlto == 0) _tInicioVientoAlto = ahora;
            _tInicioVientoBajo = 0;
        } else if (vientoKmh <= _umbralDesparkingKmh) {
            _tInicioVientoAlto = 0;
            if (_tInicioVientoBajo == 0) _tInicioVientoBajo = ahora;
        } else {
            _tInicioVientoAlto = 0;
            _tInicioVientoBajo = 0;
        }

        // ---- 2. Transiciones ----
        switch (_estado) {
            case PARKING_IDLE:
                if (_tInicioVientoAlto != 0 &&
                    (ahora - _tInicioVientoAlto) >= TIEMPO_SOSTENIDO_PARKING_MS) {
                    entrarParking(MOTIVO_VIENTO, acc);
                } else if (enlaceCaido &&
                           tiempoCaidoMs >= WatchdogManager_TIMEOUT_PARKING_MS()) {
                    entrarParking(MOTIVO_ENLACE, acc);
                }
                break;

            case PARKING_ACTIVO:
                if (_motivo == MOTIVO_VIENTO && _tInicioVientoBajo != 0 &&
                    (ahora - _tInicioVientoBajo) >= TIEMPO_SOSTENIDO_DESPARKING_MS) {
                    salirParking();
                } else if (_motivo == MOTIVO_ENLACE && !enlaceCaido) {
                    if (_tInicioVientoAlto != 0 &&
                        (ahora - _tInicioVientoAlto) >= TIEMPO_SOSTENIDO_PARKING_MS) {
                        _motivo = MOTIVO_VIENTO;
                    } else {
                        salirParking();
                    }
                }
                break;

            case PARKING_FORZADO:
                break;
        }

        // ---- 3. Modo ----
        if (_estado == PARKING_IDLE) {
            _modo = MODO_NINGUNO;
        } else if (_estado == PARKING_FORZADO || _motivo == MOTIVO_ENLACE) {
            _modo = MODO_FIJAR_CERO;
        } else if (_motivo == MOTIVO_VIENTO) {
            _modo = vientoCaotico ? MODO_FIJAR_CERO : MODO_SEGUIR_VIENTO;
        }

        // ---- 4. Acciones ----
        if (_estado == PARKING_IDLE) {
            return acc;
        }

        acc.bloquearComandos = true;
        if (_primeraEntrada) {
            acc.pararMotores = true;
            _primeraEntrada  = false;
        }

        if (_modo == MODO_FIJAR_CERO) {
            float diffAz = fabsf(azimutActual);
            if (diffAz > 180.0f) diffAz = 360.0f - diffAz;
            if (diffAz > UMBRAL_CERO_GRADOS) {
                acc.moverAzimut    = true;
                acc.azimutObjetivo = 0.0f;
            }
            if (elevacionActual > UMBRAL_CERO_GRADOS) {
                acc.moverElevacion    = true;
                acc.elevacionObjetivo = 0.0f;
            }
        } else if (_modo == MODO_SEGUIR_VIENTO) {
            // Azimut: apuntar al viento si la diferencia supera la tolerancia.
            float dif = diferenciaCircular(azimutActual, direccionVientoDeg);
            if (dif > _toleranciaDeg) {
                acc.moverAzimut    = true;
                acc.azimutObjetivo = normalizarAngulo(direccionVientoDeg);
            }
            // Elevación: siempre a 0 durante el parking (Opción C).
            if (elevacionActual > UMBRAL_CERO_GRADOS) {
                acc.moverElevacion    = true;
                acc.elevacionObjetivo = 0.0f;
            }
        }

        return acc;
    }

    // ---------------------------------------------------------------
    // Comandos del operador
    // ---------------------------------------------------------------
    // Botón de parking (1 pulsación). Comportamiento toggle:
    //   IDLE     → FORZADO
    //   FORZADO  → IDLE
    //   ACTIVO   → no hace nada (primero hay que desactivar el viento)
    // Devuelve true si ha cambiado de estado.
    bool toggleParkingForzado() {
        if (_estado == PARKING_IDLE) {
            ParkingAccion dummy;
            entrarParking(MOTIVO_FORZADO, dummy);
            return true;
        } else if (_estado == PARKING_FORZADO) {
            salirParking();
            return true;
        }
        return false;
    }

    // Desforzar el parking desde el Maestro. Solo sale si está en FORZADO.
    bool desforzarParking() {
        if (_estado == PARKING_FORZADO) {
            salirParking();
            return true;
        }
        return false;
    }

    // ---------------------------------------------------------------
    // Getters de estado
    // ---------------------------------------------------------------
    EstadoParking estado()    const { return _estado; }
    MotivoParking motivo()    const { return _motivo; }
    ModoParking   modo()      const { return _modo; }
    bool enParking()          const { return _estado != PARKING_IDLE; }
    float umbralParkingKmh()  const { return _umbralParkingKmh; }
    float umbralDesparkingKmh() const { return _umbralDesparkingKmh; }
    float toleranciaDeg()     const { return _toleranciaDeg; }

    // Actualiza los flags del sistema según el estado actual.
    // Llamar desde tareaParking o tareaSensores.
    void actualizarFlags(uint64_t& flagsSistema) const {
        // Limpiar todos los flags de parking / viento que gestiona este módulo.
        flagsSistema &= ~(FLAG_PARKING_ACTIVO | FLAG_PARKING_FORZADO |
                          FLAG_PARKING_SEGUIR_VIENTO | FLAG_PARKING_FIJAR_CERO);

        if (_estado == PARKING_FORZADO) {
            flagsSistema |= FLAG_PARKING_ACTIVO | FLAG_PARKING_FORZADO |
                            FLAG_PARKING_FIJAR_CERO;
        } else if (_estado == PARKING_ACTIVO) {
            flagsSistema |= FLAG_PARKING_ACTIVO;
            if (_modo == MODO_SEGUIR_VIENTO) flagsSistema |= FLAG_PARKING_SEGUIR_VIENTO;
            if (_modo == MODO_FIJAR_CERO)    flagsSistema |= FLAG_PARKING_FIJAR_CERO;
        }
    }

    // Helper para obtener la dirección del viento ajustada a 0..360.
    static float normalizarAngulo(float grados) {
        grados = fmodf(grados, 360.0f);
        if (grados < 0.0f) grados += 360.0f;
        return grados;
    }

    // Diferencia circular (menor ángulo) entre dos direcciones en grados.
    // Devuelve siempre un valor entre 0 y 180.
    static float diferenciaCircular(float a, float b) {
        float d = fabsf(normalizarAngulo(a) - normalizarAngulo(b));
        if (d > 180.0f) d = 360.0f - d;
        return d;
    }

private:
    EstadoParking _estado           = PARKING_IDLE;
    MotivoParking _motivo           = MOTIVO_NADA;
    ModoParking   _modo             = MODO_NINGUNO;
    bool          _primeraEntrada   = false;

    float    _umbralParkingKmh      = UMBRAL_PARKING_KMH;
    float    _umbralDesparkingKmh   = UMBRAL_DESPARKING_KMH;
    float    _toleranciaDeg         = TOLERANCIA_DEG;

    unsigned long _tInicioVientoAlto = 0;
    unsigned long _tInicioVientoBajo = 0;

    void entrarParking(MotivoParking motivo, ParkingAccion& acc) {
        _estado         = (motivo == MOTIVO_FORZADO) ? PARKING_FORZADO : PARKING_ACTIVO;
        _motivo         = motivo;
        _primeraEntrada = true;
        acc.pararMotores = true;   // primera acción: parar lo que hubiera
        Serial.printf("PARKING: entrando, motivo=%u\n", (unsigned)motivo);
    }

    void salirParking() {
        _estado         = PARKING_IDLE;
        _motivo         = MOTIVO_NADA;
        _modo           = MODO_NINGUNO;
        _primeraEntrada = false;
        Serial.println("PARKING: saliendo");
    }

    // Helper: timeout de parking por enlace (evita dependencia circular con
    // Watchdog.h si se incluye primero).
    static uint32_t WatchdogManager_TIMEOUT_PARKING_MS() {
        return 60000UL;   // 60 s, debe coincidir con Watchdog.h
    }
};

#endif // PARKING_9300_H
