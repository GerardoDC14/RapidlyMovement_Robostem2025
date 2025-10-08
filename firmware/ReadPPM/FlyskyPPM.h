#ifndef FLYSKY_PPM_H
#define FLYSKY_PPM_H

#include <Arduino.h>

// ======= Detección de arquitectura =======
// Si es ESP32, usa atributo IRAM_ATTR para interrupciones rápidas
#ifdef ARDUINO_ARCH_ESP32
  #define ISR_ATTR IRAM_ATTR
#else
  #define ISR_ATTR
#endif

// ======= Configuración del usuario =======
// Pin donde se conecta la señal PPM
#define PPM_PIN           2

// Número de canales del receptor
#define CHANNELS          6

// Tiempo mínimo entre pulsos para detectar el "sync" (nuevo frame)
#define SYNC_GAP_US       3000

// Duración mínima y máxima esperada de cada pulso
#define MIN_PULSE_US      800
#define MAX_PULSE_US      2200

// Rango de salida para mapear valores (en microsegundos)
#define OUT_MIN_US        1000
#define OUT_MAX_US        2000

// Promedio exponencial móvil (EMA) para suavizar las lecturas
#define USE_INTEGER_EMA   1     // usar versión entera del EMA
#define EMA_SHIFT         3     // alpha = 1/8 (suavizado moderado)

// ======= Variables y funciones visibles =======
// Arreglo con los valores crudos de cada canal en microsegundos
extern volatile uint16_t ppmRaw[CHANNELS];

// Indica si un frame completo ha llegado (true cuando se actualizan todos los canales)
extern volatile bool ppmFrameReady;

// Inicializa el sistema PPM (se llama una vez en setup)
void initPPM();

// Lee los pulsos y actualiza los valores (llamar dentro del loop)
void readPPM();

// Devuelve el valor del canal (0–1000) ya filtrado y mapeado
int getChannel(uint8_t ch);

// Devuelve el valor crudo del canal (en microsegundos)
uint16_t getRawUs(uint8_t ch);

#endif
