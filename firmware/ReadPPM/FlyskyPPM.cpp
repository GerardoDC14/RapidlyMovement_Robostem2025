#include "FlyskyPPM.h"

// ======= Estado interno =======
// Variables globales que almacenan los valores y estado del decodificador PPM
volatile uint16_t ppmRaw[CHANNELS];   // valores crudos de cada canal
volatile uint8_t  ppmIndex = 0;       // índice actual del canal
volatile uint32_t lastEdge = 0;       // tiempo del último flanco detectado
volatile bool     ppmFrameReady = false;  // indica si se recibió un frame completo

static uint16_t smoothed[CHANNELS];   // valores suavizados (EMA)
static bool initialized = false;      // para saber si ya se inicializó

// ======= Rutina de interrupción (ISR) =======
// Se ejecuta cada vez que llega un pulso PPM
void ISR_ATTR ppmISR() {
  uint32_t now = micros();           // tiempo actual en microsegundos
  uint32_t dt = now - lastEdge;      // duración del pulso
  lastEdge = now;                    // actualiza el tiempo del último flanco

  // Si el tiempo entre pulsos es mayor al de sincronía, empieza nuevo frame
  if (dt > SYNC_GAP_US) {
    ppmIndex = 0;
    return;
  }

  // Si el pulso está dentro del rango válido, se guarda en el canal actual
  if (dt >= MIN_PULSE_US && dt <= MAX_PULSE_US) {
    if (ppmIndex < CHANNELS) {
      ppmRaw[ppmIndex] = (uint16_t)dt;
      ppmIndex++;
      // Cuando se completan todos los canales, marca frame como listo
      if (ppmIndex >= CHANNELS)
        ppmFrameReady = true;
    }
  }
}

// ======= Funciones auxiliares =======

// Promedio exponencial móvil (EMA) para suavizar lecturas
static inline uint16_t ema(uint16_t prev, uint16_t x) {
#if USE_INTEGER_EMA
  int32_t diff = (int32_t)x - (int32_t)prev;
  return (uint16_t)((int32_t)prev + (diff >> EMA_SHIFT)); // versión entera (más rápida)
#else
  const float alpha = 0.2f;
  return (uint16_t)((float)prev + alpha * ((float)x - (float)prev)); // versión flotante
#endif
}

// Limita un valor dentro de un rango
static inline int clampi(int v, int lo, int hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

// Mapea el valor en microsegundos (1000–2000) a un rango 0–1000
static inline int mapUsTo0_1000(uint16_t us) {
  if (us <= OUT_MIN_US) return 0;
  if (us >= OUT_MAX_US) return 1000;
  long num = (long)(us - OUT_MIN_US) * 1000L;
  long den = (long)(OUT_MAX_US - OUT_MIN_US);
  return (int)(num / den);
}

// ======= Funciones principales (API) =======

// Inicializa el sistema PPM (pin y interrupción)
void initPPM() {
  pinMode(PPM_PIN, INPUT_PULLUP);
  lastEdge = micros();
  attachInterrupt(digitalPinToInterrupt(PPM_PIN), ppmISR, FALLING); // interrupción por flanco de bajada
}

// Lee los datos cuando llega un nuevo frame
void readPPM() {
  if (!ppmFrameReady) return; // si no hay frame nuevo, salir

  // Copia los valores protegidos por interrupción
  noInterrupts();
  uint16_t local[CHANNELS];
  for (uint8_t i = 0; i < CHANNELS; ++i)
    local[i] = ppmRaw[i];
  ppmFrameReady = false;
  interrupts();

  // Primera vez: inicializa los valores suavizados
  if (!initialized) {
    for (uint8_t i = 0; i < CHANNELS; ++i)
      smoothed[i] = local[i];
    initialized = true;
  } 
  // Luego aplica el EMA para suavizar cambios
  else {
    for (uint8_t i = 0; i < CHANNELS; ++i)
      smoothed[i] = ema(smoothed[i], local[i]);
  }
}

// Devuelve el valor del canal (mapeado 0–1000)
int getChannel(uint8_t ch) {
  if (ch < 1 || ch > CHANNELS) return 0;
  return mapUsTo0_1000(smoothed[ch - 1]);
}

// Devuelve el valor crudo en microsegundos
uint16_t getRawUs(uint8_t ch) {
  if (ch < 1 || ch > CHANNELS) return 0;
  return smoothed[ch - 1];
}
