// ============================================================================
// CONTROLLER 9300 ARO/SAT - DRIVER SC16IS752 (SC16IS752.h)
// Fichero: SC16IS752.h
// Versión: 1.0.20
// Autor: EA2EBK
// Fecha: Diciembre 2026
// ============================================================================
// CAMBIOS v1.0.18 - v1.0.19 - v1.0.20
// --------------
//  · Sin cambios funcionales. Sólo actualización de versión para unificar
//    el proyecto v1.0.20.
// ============================================================================
// Driver común para el expansor UART I2C SC16IS752.
//
// USO EN EL MAESTRO:
//   - Bus I2C: Wire (SDA=8, SCL=9)
//   - Dirección: 0x48 (o 0x49 si el jumper A0 está en 3.3V)
//   - Canal A: rotor PC (RS-232, via MAX3232 o conversor USB/RS232/RS485)
//   - Canal B: reserva
//
// USO EN EL ESCLAVO:
//   - Bus I2C: Wire1 (SDA=15, SCL=16)
//   - Dirección: 0x48 (0x49 reserva)
//   - Canal A: sensor de viento XS-WSDS01 (RS-485, via MAX13487E con
//     auto-DE/RE por hardware, sin necesidad de GPIO de control)
//   - Canal B: reserva
//
// CARACTERÍSTICAS
// ---------------
//  - Configuración de baudios (con cristal de 1.8432 MHz por defecto).
//  - Escritura/lectura con buffer de hardware del chip (FIFO 64 B).
//  - Protección por mutex del bus I2C (opcional; si no se pasa mutex,
//    el llamante es responsable de protegerlo).
//  - Método flush() con timeout para esperar a que se vacíe el FIFO de TX.
//  - No gestiona DE/RE: el transceptor MAX13487E lo hace por hardware.
//    Si en el futuro se usa un transceptor sin auto-DE/RE, se puede
//    añadir un GPIO de control externo.
// ============================================================================

#ifndef SC16IS752_9300_H
#define SC16IS752_9300_H

#include <Arduino.h>
#include <Wire.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

// ============================================================================
// REGISTROS DEL SC16IS752 (dirección ya desplazada a bits 3..7)
// ============================================================================
// El chip usa A0..A2 del bus I2C para seleccionar el registro, pero en
// nuestro caso esos bits vienen del byte de dirección del registro en el
// protocolo I2C (reg | (ch << 1)). Los valores aquí son el byte completo
// que hay que escribir en el bus.
#define SC16_REG_RHR    (0x00 << 3)   // Receive Holding Register (lectura)
#define SC16_REG_THR    (0x00 << 3)   // Transmit Holding Register (escritura)
#define SC16_REG_IER    (0x01 << 3)   // Interrupt Enable Register
#define SC16_REG_FCR    (0x02 << 3)   // FIFO Control Register
#define SC16_REG_IIR    (0x02 << 3)   // Interrupt Identification Register (lectura)
#define SC16_REG_LCR    (0x03 << 3)   // Line Control Register
#define SC16_REG_MCR    (0x04 << 3)   // Modem Control Register
#define SC16_REG_LSR    (0x05 << 3)   // Line Status Register
#define SC16_REG_TXLVL  (0x08 << 3)   // TX FIFO Level
#define SC16_REG_RXLVL  (0x09 << 3)   // RX FIFO Level
#define SC16_REG_DLL    (0x00 << 3)   // Divisor Latch Low (con LCR[7]=1)
#define SC16_REG_DLH    (0x01 << 3)   // Divisor Latch High (con LCR[7]=1)

#define SC16_XTAL_HZ_DEFECTO   1843200UL

// ============================================================================
// CLASE SC16IS752
// ============================================================================
class SC16IS752 {
public:
    // Constructor.
    //   wire    : bus I2C al que está conectado el chip.
    //   addr    : dirección I2C del chip (0x48 o 0x49 típicamente).
    //   channel : 0 = canal A, 1 = canal B.
    //   mutex   : mutex del bus I2C. Puede ser nullptr si el llamante protege
    //             el bus por su cuenta. Si se pasa, la clase lo toma y suelta
    //             alrededor de cada operación I2C.
    SC16IS752(TwoWire& wire, uint8_t addr, uint8_t channel,
              SemaphoreHandle_t* mutex = nullptr)
        : _wire(wire), _addr(addr), _ch(channel), _mutex(mutex) {}

    // Inicializa el canal a la velocidad indicada.
    // Devuelve true si la configuración se ha aplicado correctamente
    // (verifica leyendo LCR).
    bool begin(uint32_t baud, uint32_t xtalHz = SC16_XTAL_HZ_DEFECTO) {
        if (baud == 0) return false;
        _xtal = xtalHz;
        _baud = baud;

        lock();
        uint16_t divisor = (uint16_t)(_xtal / (baud * 16UL));

        writeReg(SC16_REG_LCR, 0x80);                 // DLAB=1
        writeReg(SC16_REG_DLL, (uint8_t)(divisor & 0xFF));
        writeReg(SC16_REG_DLH, (uint8_t)(divisor >> 8));
        writeReg(SC16_REG_LCR, 0x03);                 // 8N1, DLAB=0
        writeReg(SC16_REG_FCR, 0x07);                 // FIFO enable + reset TX/RX
        writeReg(SC16_REG_IER, 0x01);                 // RX data available interrupt

        uint8_t test = readReg(SC16_REG_LCR);
        unlock();
        return (test == 0x03);
    }

    // Reconfigura el canal a otros baudios en caliente.
    void setBaud(uint32_t baud, uint32_t xtalHz = 0) {
        if (baud == 0) return;
        if (xtalHz) _xtal = xtalHz;
        _baud = baud;

        lock();
        uint16_t divisor = (uint16_t)(_xtal / (baud * 16UL));
        uint8_t lcr = readReg(SC16_REG_LCR);
        writeReg(SC16_REG_LCR, lcr | 0x80);           // DLAB=1
        writeReg(SC16_REG_DLL, (uint8_t)(divisor & 0xFF));
        writeReg(SC16_REG_DLH, (uint8_t)(divisor >> 8));
        writeReg(SC16_REG_LCR, lcr & 0x7F);           // DLAB=0
        unlock();
    }

    // Bytes disponibles en el FIFO de RX.
    int available() {
        lock();
        int n = readReg(SC16_REG_RXLVL);
        unlock();
        return n;
    }

    // Lee un byte del FIFO de RX. Devuelve -1 si no hay datos.
    int read() {
        lock();
        int c = -1;
        if (readReg(SC16_REG_RXLVL) > 0) {
            c = readReg(SC16_REG_RHR);
        }
        unlock();
        return c;
    }

    // Escribe un byte en el FIFO de TX.
    // Devuelve 1 si se ha escrito, 0 si el FIFO está lleno o el chip no
    // responde (con timeout de 100 ms).
    size_t write(uint8_t b) {
        uint32_t t0 = millis();
        while (millis() - t0 < 100) {
            lock();
            bool hueco = (readReg(SC16_REG_TXLVL) > 0);
            if (hueco) writeReg(SC16_REG_THR, b);
            unlock();
            if (hueco) return 1;
            vTaskDelay(pdMS_TO_TICKS(1));
        }
        return 0;
    }

    // Escribe un buffer completo.
    size_t write(const uint8_t* buf, size_t len) {
        size_t escritos = 0;
        for (size_t i = 0; i < len; i++) {
            if (write(buf[i]) == 0) break;
            escritos++;
        }
        return escritos;
    }

    // Escribe una cadena terminada en '\0'.
    size_t print(const char* str) {
        if (!str) return 0;
        return write((const uint8_t*)str, strlen(str));
    }

    // Espera a que se vacíe el FIFO de TX (o hasta 200 ms).
    void flush() {
        uint32_t t0 = millis();
        while (millis() - t0 < 200) {
            lock();
            uint8_t n = readReg(SC16_REG_TXLVL);
            unlock();
            if (n == 0) return;
            vTaskDelay(pdMS_TO_TICKS(1));
        }
    }

    // Desactiva el canal (no lo apaga, solo deja de usarlo).
    void end() {
        lock();
        writeReg(SC16_REG_IER, 0x00);   // desactiva interrupciones
        unlock();
    }

    // Última velocidad configurada.
    uint32_t baudios() const { return _baud; }

private:
    TwoWire&           _wire;
    uint8_t            _addr;
    uint8_t            _ch;
    SemaphoreHandle_t* _mutex;
    uint32_t           _xtal = SC16_XTAL_HZ_DEFECTO;
    uint32_t           _baud = 9600;

    void lock() {
        if (_mutex) xSemaphoreTake(*_mutex, portMAX_DELAY);
    }
    void unlock() {
        if (_mutex) xSemaphoreGive(*_mutex);
    }

    void writeReg(uint8_t reg, uint8_t val) {
        _wire.beginTransmission(_addr);
        _wire.write(reg | (_ch << 1));
        _wire.write(val);
        _wire.endTransmission();
    }

    uint8_t readReg(uint8_t reg) {
        _wire.beginTransmission(_addr);
        _wire.write(reg | (_ch << 1));
        _wire.endTransmission(false);
        _wire.requestFrom((uint8_t)_addr, (uint8_t)1);
        return _wire.available() ? _wire.read() : 0;
    }
};

#endif // SC16IS752_9300_H
