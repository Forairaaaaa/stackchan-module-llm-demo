/*
 * SPDX-FileCopyrightText: 2024 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#include <Arduino.h>

// https://github.com/m5stack/lv_m5_emulator/blob/main/src/utility/lvgl_port_m5stack.cpp
#include <M5Unified.hpp>
#include <cstdlib>  // for aligned_alloc
#include <cstring>  // for memset
#include <lvgl.h>

static SemaphoreHandle_t xGuiSemaphore;

#define LV_BUFFER_LINE 120

static void lvgl_tick_timer(void *arg)
{
    (void)arg;
    lv_tick_inc(10);
}

static void lvgl_rtos_task(void *pvParameter)
{
    (void)pvParameter;
    while (1) {
        if (pdTRUE == xSemaphoreTake(xGuiSemaphore, portMAX_DELAY)) {
            lv_timer_handler();
            xSemaphoreGive(xGuiSemaphore);
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

static void lvgl_flush_cb(lv_display_t *disp, const lv_area_t *area, uint8_t *px_map)
{
    M5GFX &gfx = *(M5GFX *)lv_display_get_driver_data(disp);

    uint32_t w      = (area->x2 - area->x1 + 1);
    uint32_t h      = (area->y2 - area->y1 + 1);
    uint32_t pixels = w * h;

    gfx.startWrite();
    gfx.setAddrWindow(area->x1, area->y1, w, h);

    // Critical fix: Use safe pixel writing method to avoid M5GFX SIMD optimizations
    // Break large transfers into small chunks to avoid problematic copy_rgb_fast function
    const uint32_t SAFE_CHUNK_SIZE = 8192;  // 8K pixels per chunk, suitable for small buffer settings

    if (pixels > SAFE_CHUNK_SIZE) {
        // Chunked transmission for large data
        const lgfx::rgb565_t *src = (const lgfx::rgb565_t *)px_map;
        uint32_t remaining        = pixels;
        uint32_t offset           = 0;

        while (remaining > 0) {
            uint32_t chunk_size = (remaining > SAFE_CHUNK_SIZE) ? SAFE_CHUNK_SIZE : remaining;
            gfx.writePixels(src + offset, chunk_size);
            offset += chunk_size;
            remaining -= chunk_size;
        }
    } else {
        // Direct transmission for small data
        gfx.writePixels((lgfx::rgb565_t *)px_map, pixels);
    }

    gfx.endWrite();

    lv_display_flush_ready(disp);
}

static void lvgl_read_cb(lv_indev_t *indev, lv_indev_data_t *data)
{
    M5GFX &gfx = *(M5GFX *)lv_indev_get_driver_data(indev);
    uint16_t touchX, touchY;

    bool touched = gfx.getTouch(&touchX, &touchY);
    if (!touched) {
        data->state = LV_INDEV_STATE_REL;
    } else {
        data->state   = LV_INDEV_STATE_PR;
        data->point.x = touchX;
        data->point.y = touchY;
    }
}

void lvgl_port_init(M5GFX &gfx)
{
    lv_init();

    static lv_display_t *disp = lv_display_create(gfx.width(), gfx.height());
    if (disp == NULL) {
        printf("lv_display_create failed\n");
        return;
    }

    lv_display_set_driver_data(disp, &gfx);
    lv_display_set_flush_cb(disp, lvgl_flush_cb);

    static uint8_t *buf1 = (uint8_t *)heap_caps_malloc(gfx.width() * LV_BUFFER_LINE, MALLOC_CAP_SPIRAM);
    static uint8_t *buf2 = (uint8_t *)heap_caps_malloc(gfx.width() * LV_BUFFER_LINE, MALLOC_CAP_SPIRAM);
    lv_display_set_buffers(disp, (void *)buf1, (void *)buf2, gfx.width() * LV_BUFFER_LINE,
                           LV_DISPLAY_RENDER_MODE_PARTIAL);

    static lv_indev_t *indev = lv_indev_create();
    LV_ASSERT_MALLOC(indev);
    if (indev == NULL) {
        printf("lv_indev_create failed\n");
        return;
    }
    lv_indev_set_driver_data(indev, &gfx);
    lv_indev_set_type(indev, LV_INDEV_TYPE_POINTER);
    lv_indev_set_read_cb(indev, lvgl_read_cb);
    lv_indev_set_display(indev, disp);

    xGuiSemaphore                                     = xSemaphoreCreateMutex();
    const esp_timer_create_args_t periodic_timer_args = {.callback = &lvgl_tick_timer, .name = "lvgl_tick_timer"};
    esp_timer_handle_t periodic_timer;
    ESP_ERROR_CHECK(esp_timer_create(&periodic_timer_args, &periodic_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(periodic_timer, 10 * 1000));
    xTaskCreate(lvgl_rtos_task, "lvgl_rtos_task", 4096 * 2, NULL, 1, NULL);
}

bool lvgl_port_lock(void)
{
    return xSemaphoreTake(xGuiSemaphore, portMAX_DELAY) == pdTRUE ? true : false;
}

void lvgl_port_unlock(void)
{
    xSemaphoreGive(xGuiSemaphore);
}

#include "stackchan/stackchan.h"
#include <smooth_ui_toolkit.hpp>
#include <uitk/short_namespace.hpp>
#include <M5ModuleLLM.h>

using namespace stackchan;

class LvglLockGuard {
public:
    LvglLockGuard()
    {
        lvgl_port_lock();
    }
    ~LvglLockGuard()
    {
        lvgl_port_unlock();
    }
};

void hal_io_expander_init();
void hal_servo_init();

M5ModuleLLM module_llm;
M5ModuleLLM_VoiceAssistant voice_assistant(&module_llm);

/* On ASR data callback */
void on_asr_data_input(String data, bool isFinish, int index){
    // M5.Display.setTextColor(TFT_GREEN, TFT_BLACK);
    // // M5.Display.setFont(&fonts::efontCN_12);  // Support Chinese display
    // M5.Display.printf(">> %s\n", data.c_str());

    // /* If ASR data is finish */
    // if (isFinish) {
    //     M5.Display.setTextColor(TFT_YELLOW, TFT_BLACK);
    //     M5.Display.print(">> ");
    // }

    // printf("%s", data.c_str());
    // if (isFinish) {
    //     printf("\n");
    // }
};

static std::string speech_buffer;
static bool speech_request = false;

/* On LLM data callback */
void on_llm_data_input(String data, bool isFinish, int index)
{
    // M5.Display.print(data);

    // /* If LLM data is finish */
    // if (isFinish) {
    //     M5.Display.print("\n");
    // }

    printf("%s", data.c_str());
    if (isFinish) {
        printf("\n");
    }

    static int speaking_modifier_id = -1;

    speech_buffer += data.c_str();

    // if (buffer.size() > 34) {
    //     LvglLockGuard lock;
    //     auto &avatar = GetStackChan().avatar();
    //     avatar.setSpeech(buffer);
    //     if (speaking_modifier_id < 0) {
    //         speaking_modifier_id = GetStackChan().addModifier(std::make_unique<SpeakingModifier>(3000));
    //     }
    //     buffer.clear();
    // }

    // {
    //     LvglLockGuard lock;
    //     auto &avatar = GetStackChan().avatar();
    //     avatar.setSpeech(data.c_str());
    //     if (speaking_modifier_id < 0) {
    //         speaking_modifier_id = GetStackChan().addModifier(std::make_unique<SpeakingModifier>(3000));
    //     }
    // }

    if (isFinish) {
        speech_request = true;
    }
};

void handle_speech_request()
{
    static size_t speech_index            = 0;
    static unsigned long next_speech_time = 0;

    if (speech_buffer.empty()) {
        speech_index = 0;
        return;
    }

    if (millis() < next_speech_time) {
        return;
    }

    size_t remaining = speech_buffer.length() - speech_index;

    /* Wait for enough data or finish signal */
    if (remaining < 10 && !speech_request) {
        return;
    }

    /* Check if all spoken */
    if (remaining == 0) {
        if (speech_request) {
            speech_buffer.clear();
            speech_index   = 0;
            speech_request = false;
            {
                LvglLockGuard lock;
                GetStackChan().avatar().setSpeech("");
            }
        }
        return;
    }

    /* Calculate chunk size */
    size_t chunk_len = (remaining > 60) ? 60 : remaining;

    // Ensure UTF-8 safety
    while (chunk_len > 0 && speech_index + chunk_len < speech_buffer.length()) {
        char c = speech_buffer[speech_index + chunk_len];
        if ((c & 0xC0) == 0x80) {
            chunk_len--;
        } else {
            break;
        }
    }

    std::string text_part = speech_buffer.substr(speech_index, chunk_len);

    // Remove newlines
    for (char &c : text_part) {
        if (c == '\n') {
            c = ' ';
        }
    }

    // Display
    {
        LvglLockGuard lock;
        GetStackChan().avatar().setSpeech(text_part.c_str());

        // Estimate duration
        int duration = text_part.length() * 100;
        if (duration < 1500) {
            duration = 1500;
        }

        // Start speaking motion
        GetStackChan().addModifier(std::make_unique<SpeakingModifier>(duration));

        next_speech_time = millis() + duration;
    }

    speech_index += chunk_len;
}

void setup()
{
    delay(2000);
    M5.begin();

    hal_io_expander_init();
    hal_servo_init();

    uitk::ui_hal::on_delay([](uint32_t ms) { M5.delay(ms); });
    uitk::ui_hal::on_get_tick([]() { return M5.millis(); });

    lvgl_port_init(M5.Display);

    {
        LvglLockGuard lock;

        auto avatar = std::make_unique<stackchan::avatar::DefaultAvatar>();
        avatar->init(lv_screen_active());
        GetStackChan().attachAvatar(std::move(avatar));

        GetStackChan().addModifier(std::make_unique<stackchan::BreathModifier>());
        GetStackChan().addModifier(std::make_unique<stackchan::BlinkModifier>());
        GetStackChan().addModifier(std::make_unique<stackchan::IdleExpressionModifier>());
    }

    /* Init module serial port */
    // int rxd = 16, txd = 17;  // Basic
    // int rxd = 13, txd = 14;  // Core2
    // int rxd = 18, txd = 17;  // CoreS3
    int rxd = M5.getPin(m5::pin_name_t::port_c_rxd);
    int txd = M5.getPin(m5::pin_name_t::port_c_txd);
    Serial2.begin(115200, SERIAL_8N1, rxd, txd);

    /* Init module */
    module_llm.begin(&Serial2);

    /* Make sure module is connected */
    // M5.Display.printf(">> Check ModuleLLM connection..\n");
    {
        LvglLockGuard lock;
        GetStackChan().avatar().setSpeech("Check ModuleLLM connection..");
    }
    while (1) {
        if (module_llm.checkConnection()) {
            break;
        }

        delay(10);
        LvglLockGuard lock;
        GetStackChan().update();
    }

    /* Begin voice assistant preset */
    // M5.Display.printf(">> Begin voice assistant..\n");
    {
        LvglLockGuard lock;
        GetStackChan().avatar().setSpeech("Begin voice assistant..");
    }
    // int ret = voice_assistant.begin("HELLO");
    // int ret = voice_assistant.begin("你好你好", "", "zh_CN"); // Chinese kws and asr
    // int ret = voice_assistant.begin("Hi, Stackchan", "You are StackChan, an ai assistance robot.");
    // int ret = voice_assistant.begin("Hi, Stackchan");
    int ret = voice_assistant.begin("HELLO", "You are StackChan, an ai assistance robot.");
    // int ret = voice_assistant.begin("HI STACKCHAN", "You are StackChan, an ai assistance robot.");
    // if (ret != MODULE_LLM_OK) {
    //     {
    //         LvglLockGuard lock;
    //         GetStackChan().avatar().setSpeech("Begin voice assistant failed");
    //     }
    //     while (1) {
    //         delay(10);
    //         LvglLockGuard lock;
    //         GetStackChan().update();
    //     }
    // }

    /* Register on ASR data callback function */
    voice_assistant.onAsrDataInput(on_asr_data_input);

    /* Register on LLM data callback function */
    voice_assistant.onLlmDataInput(on_llm_data_input);

    // M5.Display.printf(">> Voice assistant ready\n");
    {
        LvglLockGuard lock;
        GetStackChan().addModifier(std::make_unique<TimedSpeechModifier>("Voice assistant ready", 3000));
    }
    M5.Speaker.tone(1000, 50);
}

void loop()
{
    /* Keep voice assistant preset update */
    voice_assistant.update();

    handle_speech_request();

    // delay(10);
    LvglLockGuard lock;
    GetStackChan().update();
}
