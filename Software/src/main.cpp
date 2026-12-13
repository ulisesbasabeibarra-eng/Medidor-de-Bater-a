#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h> 
#include <Adafruit_SSD1306.h>
#include <math.h>

// =====================================================
// OLED 128x32
// =====================================================
constexpr int SCREEN_WIDTH = 128;
constexpr int SCREEN_HEIGHT = 32;
constexpr int OLED_RESET = -1;
constexpr uint8_t OLED_ADDR = 0x3C;

constexpr int I2C_SDA = 8;
constexpr int I2C_SCL = 9;

Adafruit_SSD1306 display(
    SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET
);

// =====================================================
// ADC - ESP32-S3
// =====================================================
constexpr int MAX_CELLS = 6;

constexpr uint8_t CELL_PINS[MAX_CELLS] = {
    2, 3, 4, 5, 6, 7
};

// Diferencial:
// Ri = 6.8k en ambas entradas.
// Rf = 2.7k y resistencia a GND = 2.7k.
constexpr float R_I_OHMS = 6800.0f;
constexpr float R_F_OHMS = 2700.0f;

constexpr float DIFFERENTIAL_GAIN =
    R_F_OHMS / R_I_OHMS;

// ATENCION: ajustar al circuito REAL de C1.
//
// Si C1 tiene la misma reducción que los diferenciales:
constexpr float C1_GAIN = DIFFERENTIAL_GAIN;
//
// Si C1 utiliza un divisor pasivo:
// C1_GAIN = R_ABAJO / (R_ARRIBA + R_ABAJO)
//
// Ejemplo: 6.8k arriba y 2.7k abajo:
// constexpr float C1_GAIN = 2700.0f / (6800.0f + 2700.0f);
//
// No conectar C1 directamente desde un seguidor:
// podría entregar 4.2 V al ADC.

constexpr float CHANNEL_GAIN[MAX_CELLS] = {
    C1_GAIN,
    DIFFERENTIAL_GAIN,
    DIFFERENTIAL_GAIN,
    DIFFERENTIAL_GAIN,
    DIFFERENTIAL_GAIN,
    DIFFERENTIAL_GAIN
};

// Correcciones individuales de calibración.
// Las correcciones se aplican a la tensión de celda.
constexpr float CAL_SCALE[MAX_CELLS] = {
    1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f
};

constexpr float CAL_OFFSET_V[MAX_CELLS] = {
    0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f
};

// =====================================================
// Detección y advertencias
// =====================================================

// 0 = detección automática.
// 1..6 = cantidad conocida de celdas.
//
// La detección automática solo es válida si los canales
// sin celda entregan una salida cercana a cero.
constexpr int EXPECTED_CELLS = 0;

static_assert(
    EXPECTED_CELLS >= 0 && EXPECTED_CELLS <= MAX_CELLS,
    "EXPECTED_CELLS debe estar entre 0 y 6"
);

// Umbral de detección, NO umbral seguro de descarga.
constexpr float DETECT_MIN_V = 1.00f;

// Límites de plausibilidad de una lectura.
// Una lectura fuera de estos límites se reporta como error.
constexpr float PLAUSIBLE_MIN_V = 0.50f;
constexpr float PLAUSIBLE_MAX_V = 4.50f;

// Advertencias para LiPo convencional de 4.20 V/celda.
constexpr float LOW_CELL_V = 3.30f;
constexpr float HIGH_CELL_V = 4.25f;

// =====================================================
// Muestreo
// =====================================================
constexpr int ADC_SAMPLES = 32;
constexpr unsigned long SAMPLE_PERIOD_MS = 250;
constexpr unsigned long PAGE_PERIOD_MS = 2500;

// =====================================================
// Curva aproximada de carga en reposo
// =====================================================
struct CurvePoint {
    float volts;
    float percent;
};

constexpr CurvePoint LIPO_CURVE[] = {
    {3.30f,   0.0f},
    {3.50f,   5.0f},
    {3.65f,  15.0f},
    {3.75f,  32.0f},
    {3.82f,  50.0f},
    {3.90f,  68.0f},
    {4.00f,  82.0f},
    {4.10f,  92.0f},
    {4.20f, 100.0f}
};

constexpr size_t CURVE_POINTS =
    sizeof(LIPO_CURVE) / sizeof(LIPO_CURVE[0]);

struct PackReading {
    float cellVolts[MAX_CELLS] = {};
    float cellPercent[MAX_CELLS] = {};

    int cellCount = 0;
    float totalVoltage = 0.0f;
    float avgCellV = 0.0f;
    float avgPercent = 0.0f;

    bool readingError = false;
    bool lowCell = false;
    bool highCell = false;
};

// =====================================================
// Convertir tensión a porcentaje
// =====================================================
float voltageToPercent(float voltage) {
    if (voltage <= LIPO_CURVE[0].volts) {
        return 0.0f;
    }

    if (voltage >= LIPO_CURVE[CURVE_POINTS - 1].volts) {
        return 100.0f;
    }

    for (size_t i = 0; i + 1 < CURVE_POINTS; ++i) {
        if (voltage <= LIPO_CURVE[i + 1].volts) {
            const float v0 = LIPO_CURVE[i].volts;
            const float v1 = LIPO_CURVE[i + 1].volts;
            const float p0 = LIPO_CURVE[i].percent;
            const float p1 = LIPO_CURVE[i + 1].percent;

            return p0 + ((voltage - v0) / (v1 - v0))
                        * (p1 - p0);
        }
    }

    return 0.0f;
}

// =====================================================
// Leer una celda a través de su acondicionamiento
// =====================================================
float readCellVoltage(int channel) {
    const uint8_t pin = CELL_PINS[channel];

    // Descartar la primera lectura al cambiar de canal.
    (void)analogReadMilliVolts(pin);
    delayMicroseconds(200);

    uint32_t sumMv = 0;

    for (int i = 0; i < ADC_SAMPLES; ++i) {
        sumMv += analogReadMilliVolts(pin);
        delayMicroseconds(100);
    }

    const float voltageADC =
        static_cast<float>(sumMv) /
        static_cast<float>(ADC_SAMPLES) / 1000.0f;

    // Los diferenciales ya separan cada celda:
    // NO restar las lecturas de canales consecutivos.
    const float cellVoltage =
        (voltageADC / CHANNEL_GAIN[channel])
        * CAL_SCALE[channel]
        + CAL_OFFSET_V[channel];

    return cellVoltage;
}

// =====================================================
// Evaluar pack
// =====================================================
PackReading evaluatePack() {
    PackReading r;

    for (int i = 0; i < MAX_CELLS; ++i) {
        r.cellVolts[i] = readCellVoltage(i);
    }

    if (EXPECTED_CELLS > 0) {
        r.cellCount = EXPECTED_CELLS;
    } else {
        bool missingChannel = false;

        // Detectar canales consecutivos desde C1.
        for (int i = 0; i < MAX_CELLS; ++i) {
            if (!isfinite(r.cellVolts[i])) {
                r.readingError = true;
                continue;
            }

            const bool present =
                r.cellVolts[i] >= DETECT_MIN_V;

            if (!present) {
                missingChannel = true;
            } else if (missingChannel) {
                // Hay una celda aparente después de un canal ausente.
                r.readingError = true;
            } else {
                ++r.cellCount;
            }
        }
    }

    if (r.cellCount == 0) {
        return r;
    }

    float sumPercent = 0.0f;

    for (int i = 0; i < r.cellCount; ++i) {
        const float voltage = r.cellVolts[i];

        if (!isfinite(voltage) ||
            voltage < PLAUSIBLE_MIN_V ||
            voltage > PLAUSIBLE_MAX_V) {
            r.readingError = true;
            continue;
        }

        r.cellPercent[i] = voltageToPercent(voltage);
        r.totalVoltage += voltage;
        sumPercent += r.cellPercent[i];

        if (voltage < LOW_CELL_V) {
            r.lowCell = true;
        }

        if (voltage > HIGH_CELL_V) {
            r.highCell = true;
        }
    }

    // No presentar totales o porcentajes si hay un error.
    if (!r.readingError) {
        r.avgCellV =
            r.totalVoltage / static_cast<float>(r.cellCount);

        r.avgPercent =
            sumPercent / static_cast<float>(r.cellCount);
    }

    return r;
}

// =====================================================
// Mostrar información en OLED
// =====================================================
void renderScreen(const PackReading& r, bool firstPage) {
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextWrap(false);
    display.setTextSize(1);

    if (r.readingError) {
        display.setCursor(0, 0);
        display.print("ERROR DE LECTURA");
        display.setCursor(0, 11);
        display.print("Revisar conexiones");
        display.setCursor(0, 22);
        display.print("y salidas de amp-op");
        display.display();
        return;
    }

    if (r.cellCount == 0) {
        display.setCursor(0, 4);
        display.print("Bateria no detectada");
        display.setCursor(0, 18);
        display.print("Conectar balanceador");
        display.display();
        return;
    }

    // Izquierda: porcentaje.
    display.setTextSize(2);
    display.setCursor(0, 0);
    display.print(static_cast<int>(lroundf(r.avgPercent)));
    display.print("%");

    // Cantidad de celdas y advertencia.
    display.setTextSize(1);
    display.setCursor(0, 17);
    display.print(r.cellCount);
    display.print("S");

    if (r.highCell) {
        display.print(" ALTA");
    } else if (r.lowCell) {
        display.print(" BAJA");
    }

    // Voltaje total.
    display.setCursor(0, 25);
    display.print(r.totalVoltage, 2);
    display.print("V");

    // Derecha: una celda por línea.
    const int startCell =
        (r.cellCount > 3 && !firstPage) ? 3 : 0;

    int endCell = startCell + 3;
    if (endCell > r.cellCount) {
        endCell = r.cellCount;
    }

    for (int i = startCell; i < endCell; ++i) {
        display.setCursor(64, (i - startCell) * 11);
        display.print("C");
        display.print(i + 1);
        display.print(" ");
        display.print(r.cellVolts[i], 2);
        display.print("V");
    }

    display.display();
}

// =====================================================
// Monitor serie
// =====================================================
void printReading(const PackReading& r) {
    if (r.readingError) {
        Serial.println(
            "ERROR: lectura no plausible o canales incompletos."
        );
    } else if (r.cellCount == 0) {
        Serial.println("Bateria no detectada.");
    } else {
        Serial.print(r.cellCount);
        Serial.print("S | Total: ");
        Serial.print(r.totalVoltage, 2);
        Serial.print("V | Promedio: ");
        Serial.print(r.avgCellV, 2);
        Serial.print("V | Carga aprox.: ");
        Serial.print(r.avgPercent, 1);
        Serial.print("%");

        if (r.lowCell) {
            Serial.print(" | ADVERTENCIA: celda baja");
        }

        if (r.highCell) {
            Serial.print(" | ADVERTENCIA: sobretension");
        }

        Serial.println();
    }

    // Mostrar los seis canales también cuando hay error.
    for (int i = 0; i < MAX_CELLS; ++i) {
        Serial.print("C");
        Serial.print(i + 1);
        Serial.print(": ");
        Serial.print(r.cellVolts[i], 3);
        Serial.print("V  ");
    }

    Serial.println();
}

// =====================================================
// Inicio
// =====================================================
void setup() {
    Serial.begin(115200);

    analogReadResolution(12);

    for (int i = 0; i < MAX_CELLS; ++i) {
        pinMode(CELL_PINS[i], INPUT);
        analogSetPinAttenuation(CELL_PINS[i], ADC_11db);
    }

    Wire.begin(I2C_SDA, I2C_SCL);

    if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
        Serial.println("No se pudo iniciar la OLED.");

        while (true) {
            delay(1000);
        }
    }

    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setTextWrap(false);
    display.setCursor(0, 5);
    display.print("Medidor LiPo 1S-6S");
    display.setCursor(0, 18);
    display.print("ESP32-S3");
    display.display();

    delay(700);
}

// =====================================================
// Bucle principal
// =====================================================
void loop() {
    static unsigned long lastSampleMs = 0;
    static unsigned long lastPageMs = 0;
    static bool firstPage = true;
    static PackReading reading;

    const unsigned long now = millis();
    bool refresh = false;

    if (now - lastSampleMs >= SAMPLE_PERIOD_MS) {
        lastSampleMs = now;

        reading = evaluatePack();
        printReading(reading);
        refresh = true;
    }

    if (reading.cellCount <= 3 || reading.readingError) {
        firstPage = true;
        lastPageMs = now;
    } else if (now - lastPageMs >= PAGE_PERIOD_MS) {
        lastPageMs = now;
        firstPage = !firstPage;
        refresh = true;
    }

    if (refresh) {
        renderScreen(reading, firstPage);
    }
}
