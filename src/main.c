#include <stdio.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/adc.h"

// PINES

#define PULSADOR_DERECHO     22
#define PULSADOR_IZQUIERDO   4

#define LED_VERDE    23
#define LED_ROJO     2

#define PIN_SEG_A        25
#define PIN_SEG_B        26
#define PIN_SEG_C        27
#define PIN_SEG_D        14
#define PIN_SEG_E        13
#define PIN_SEG_F        33
#define PIN_SEG_G        32

#define DIG_1      5
#define DIG_2      17
#define DIG_3      16

#define SUP_IZQ      18
#define INF_DER      21
#define SUP_DER      19
#define INF_IZQ      15

#define ADC_CHANNEL      ADC1_CHANNEL_6


// PWM - 5kHz por limitación de opto 4N25
#define PWM_FREQ_HZ      5000
#define PWM_RESOLUTION   LEDC_TIMER_8_BIT
#define PWM_MODE         LEDC_HIGH_SPEED_MODE
#define PWM_TIMER        LEDC_TIMER_0
#define PWM_CHANNEL_L    LEDC_CHANNEL_0
#define PWM_CHANNEL_R    LEDC_CHANNEL_1
#define PWM_DUTY_MAX     255

#define SAFE_REVERSE_MS  300
#define DISPLAY_DELAY_MS 2
#define BUTTON_DELAY_MS  50

typedef enum {
    DIR_RIGHT = 0,
    DIR_LEFT
} motor_dir_t;


// VARIABLES GLOBALES

static volatile int percent_power = 0;
static volatile int pwm_value     = 0;
static volatile motor_dir_t current_dir   = DIR_RIGHT;
static volatile motor_dir_t requested_dir = DIR_RIGHT;
static volatile bool is_switching = false;

static const uint8_t digits_map[10][7] = {
    {0,0,0,0,0,0,1}, // 0
    {1,0,0,1,1,1,1}, // 1
    {0,0,1,0,0,1,0}, // 2
    {0,0,0,0,1,1,0}, // 3
    {1,0,0,1,1,0,0}, // 4
    {0,1,0,0,1,0,0}, // 5
    {0,1,0,0,0,0,0}, // 6
    {0,0,0,1,1,1,1}, // 7
    {0,0,0,0,0,0,0}, // 8
    {0,0,0,0,1,0,0}  // 9
};

static const int seg_pins[7] = {
    PIN_SEG_A, PIN_SEG_B, PIN_SEG_C,
    PIN_SEG_D, PIN_SEG_E, PIN_SEG_F, PIN_SEG_G
};




// FN DE CONTROL

static void set_segments(int num) {
    for (int i = 0; i < 7; i++) {
        gpio_set_level(seg_pins[i], digits_map[num][i]);
    }
}

static void motor_off(void) {
    /* Primero apagar MOSFET P superiores */
    gpio_set_level(SUP_IZQ,  0);
    gpio_set_level(SUP_DER, 0);

    /* Esperar que los P se apaguen antes de tocar los N */
    vTaskDelay(pdMS_TO_TICKS(2));

    /* Duty MAX = LEDC siempre HIGH = 4N25 conduce = Vgs=0 = MOSFET N apagado */
    ledc_set_duty(PWM_MODE, PWM_CHANNEL_L, PWM_DUTY_MAX);
    ledc_update_duty(PWM_MODE, PWM_CHANNEL_L);
    ledc_set_duty(PWM_MODE, PWM_CHANNEL_R, PWM_DUTY_MAX);
    ledc_update_duty(PWM_MODE, PWM_CHANNEL_R);
}

static void update_leds(motor_dir_t dir) {
    if (dir == DIR_RIGHT) {
        gpio_set_level(LED_VERDE, 1);
        gpio_set_level(LED_ROJO,  0);
    } else {
        gpio_set_level(LED_VERDE, 0);
        gpio_set_level(LED_ROJO,  1);
    }
}

static void apply_motor(motor_dir_t dir, int pwm) {
    if (pwm <= 0 || is_switching) {
        motor_off();
        return;
    }

    /* Invertir duty: duty deseado alto = LEDC bajo = 4N25 no conduce = MOSFET N encendido */
    int pwm_invertido = PWM_DUTY_MAX - pwm;

    if (dir == DIR_RIGHT) {
        /* Apagar lado derecho superior antes de cualquier cambio */
        gpio_set_level(SUP_DER, 0);
        /* Canal derecho inactivo: duty MAX = MOSFET N derecho apagado */
        ledc_set_duty(PWM_MODE, PWM_CHANNEL_R, PWM_DUTY_MAX);
        ledc_update_duty(PWM_MODE, PWM_CHANNEL_R);
        /* Encender MOSFET P izquierdo superior */
        gpio_set_level(SUP_IZQ, 1);
        /* PWM invertido en MOSFET N derecho inferior */
        ledc_set_duty(PWM_MODE, PWM_CHANNEL_L, pwm_invertido);
        ledc_update_duty(PWM_MODE, PWM_CHANNEL_L);

    } else {
        /* Apagar lado izquierdo superior antes de cualquier cambio */
        gpio_set_level(SUP_IZQ, 0);
        /* Canal izquierdo inactivo: duty MAX = MOSFET N izquierdo apagado */
        ledc_set_duty(PWM_MODE, PWM_CHANNEL_L, PWM_DUTY_MAX);
        ledc_update_duty(PWM_MODE, PWM_CHANNEL_L);
        /* Encender MOSFET P derecho superior */
        gpio_set_level(SUP_DER, 1);
        /* PWM invertido en MOSFET N izquierdo inferior */
        ledc_set_duty(PWM_MODE, PWM_CHANNEL_R, pwm_invertido);
        ledc_update_duty(PWM_MODE, PWM_CHANNEL_R);
    }
}



// INICIALIZAR VARIABLES

static void gpio_init_all(void) {
    gpio_config_t out_conf = {
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = (1ULL << LED_VERDE)  | (1ULL << LED_ROJO)   |
                        (1ULL << PIN_SEG_A)  | (1ULL << PIN_SEG_B)  | (1ULL << PIN_SEG_C) |
                        (1ULL << PIN_SEG_D)  | (1ULL << PIN_SEG_E)  | (1ULL << PIN_SEG_F) |
                        (1ULL << PIN_SEG_G)  | (1ULL << DIG_1)      | (1ULL << DIG_2)     |
                        (1ULL << DIG_3)      | (1ULL << SUP_IZQ)    | (1ULL << SUP_DER)
    };
    gpio_config(&out_conf);

    gpio_config_t in_conf = {
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = (1ULL << PULSADOR_DERECHO) | (1ULL << PULSADOR_IZQUIERDO),
        .pull_up_en   = 1,
        .pull_down_en = 0
    };
    gpio_config(&in_conf);
}

static void adc_init_all(void) {
    adc1_config_width(ADC_WIDTH_BIT_12);
    adc1_config_channel_atten(ADC_CHANNEL, ADC_ATTEN_DB_11);
}

static void pwm_init_all(void) {
    ledc_timer_config_t timer_conf = {
        .speed_mode = PWM_MODE, .timer_num = PWM_TIMER,
        .duty_resolution = PWM_RESOLUTION, .freq_hz = PWM_FREQ_HZ, .clk_cfg = LEDC_AUTO_CLK
    };
    ledc_timer_config(&timer_conf);

    ledc_channel_config_t ch_l = {
        .gpio_num = INF_DER, .speed_mode = PWM_MODE,
        .channel = PWM_CHANNEL_L, .timer_sel = PWM_TIMER,
        .duty = PWM_DUTY_MAX,
        .hpoint = 0
    };
    ledc_channel_config(&ch_l);

    ledc_channel_config_t ch_r = {
        .gpio_num = INF_IZQ, .speed_mode = PWM_MODE,
        .channel = PWM_CHANNEL_R, .timer_sel = PWM_TIMER,
        .duty = PWM_DUTY_MAX,
        .hpoint = 0
    };
    ledc_channel_config(&ch_r);
}


// TAREAS

static void display_task(void *pvParameters) {
    int digit = 0;

    while (1) {
        int val = percent_power;

        int centenas = val / 100;
        int decenas  = (val / 10) % 10;
        int unidades = val % 10;

        // Apagar todos los dígitos primero
        gpio_set_level(DIG_1, 1);
        gpio_set_level(DIG_2, 1);
        gpio_set_level(DIG_3, 1);

        switch (digit) {
            case 0:
                set_segments(centenas);
                gpio_set_level(DIG_1, 0);
                break;

            case 1:
                set_segments(decenas);
                gpio_set_level(DIG_2, 0);
                break;

            case 2:
                set_segments(unidades);
                gpio_set_level(DIG_3, 0);
                break;
        }

        digit = (digit + 1) % 3;

        vTaskDelay(pdMS_TO_TICKS(DISPLAY_DELAY_MS));
    }
}

static void adc_task(void *pvParameters) {
    while (1) {
        int raw = adc1_get_raw(ADC_CHANNEL);
        percent_power = (raw * 100) / 4095;
        pwm_value = (percent_power * PWM_DUTY_MAX) / 100;

        if (!is_switching) {
            apply_motor(current_dir, pwm_value);
        }
        vTaskDelay(pdMS_TO_TICKS(40));
    }
}

static void button_task(void *pvParameters) {
    bool last_der = true, last_izq = true;

    while (1) {
        bool der = gpio_get_level(PULSADOR_DERECHO);
        bool izq = gpio_get_level(PULSADOR_IZQUIERDO);

        // Lógica Pull-up (presionado es 0)
        if (last_der == 1 && der == 0) requested_dir = DIR_RIGHT;
        if (last_izq == 1 && izq == 0) requested_dir = DIR_LEFT;

        if (requested_dir != current_dir && !is_switching) {
            is_switching = true;
            motor_off();
            vTaskDelay(pdMS_TO_TICKS(SAFE_REVERSE_MS));
            current_dir = requested_dir;
            update_leds(current_dir);
            is_switching = false;
        }

        last_der = der; last_izq = izq;
        vTaskDelay(pdMS_TO_TICKS(BUTTON_DELAY_MS));
    }
}

void app_main(void) {
    gpio_init_all();
    adc_init_all();
    pwm_init_all();

    update_leds(current_dir);
    xTaskCreate(display_task, "display", 2048, NULL, 1, NULL);
    xTaskCreate(adc_task,     "adc",     2048, NULL, 1, NULL);
    xTaskCreate(button_task,  "buttons", 2048, NULL, 1, NULL);
}
