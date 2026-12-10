#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <esp_log.h>
#include "button_bsp.h"
#include "user_app.h"
#include "gui_guider.h"
#include "lvgl_bsp.h"
#include "i2c_equipment.h"
#include "i2c_bsp.h"
#include "sdcard_bsp.h"
#include "codec_bsp.h"
#include "adc_bsp.h"
#include "esp_wifi_bsp.h"
#include "ble_scan_bsp.h"

static lv_ui init_ui;
static lv_obj_t *mic_meter;
static lv_timer_t *mic_meter_timer;
static QueueHandle_t mic_levels_queue;
I2cMasterBus I2cbus(14,13,0);
CustomSDPort *sdcardPort = NULL;
Shtc3Port *shtc3port = NULL;
EventGroupHandle_t CodecGroups;
CodecPort *codecport = NULL;
static int16_t *audio_ptr = NULL;
static bool is_Music = true;

static const char *TAG = "factory_audio";
static constexpr int sample_rate = 16000;
static constexpr int audio_channels = 2;
static constexpr int record_frames = sample_rate * 3;
// At 16 kHz, one 240-frame I2S DMA descriptor covers 15 ms.
static constexpr int meter_window_ms = 15;
static constexpr int meter_frames = sample_rate * meter_window_ms / 1000;
static constexpr int meter_refresh_ms = 30;
static constexpr int meter_release_db = 2;
static constexpr int record_bytes = record_frames * audio_channels * sizeof(int16_t);
static constexpr int meter_min_dbfs = -60;
static_assert(record_frames % meter_frames == 0, "Recording must contain whole meter windows");
static lv_obj_t *mic_bars[audio_channels];

struct MicLevels {
    int dbfs[audio_channels];
};

static void UpdateMicBars(lv_timer_t *)
{
    MicLevels levels;
    if (xQueueReceive(mic_levels_queue, &levels, 0) == pdTRUE) {
        for (int mic = 0; mic < audio_channels; ++mic) {
            lv_bar_set_value(mic_bars[mic], levels.dbfs[mic], LV_ANIM_OFF);
        }
    }
}

static void CreateMicMeter()
{
    mic_meter = lv_obj_create(init_ui.screen_cont_4);
    lv_obj_remove_style_all(mic_meter);
    lv_obj_set_pos(mic_meter, 24, 184);
    lv_obj_set_size(mic_meter, 352, 96);
    lv_obj_clear_flag(mic_meter, LV_OBJ_FLAG_SCROLLABLE);

    const char *const mic_names[] = {"MIC1", "MIC2"};
    for (int mic = 0; mic < audio_channels; ++mic) {
        const lv_coord_t row_y = mic * 52;
        lv_obj_t *label = lv_label_create(mic_meter);
        lv_label_set_text(label, mic_names[mic]);
        lv_obj_set_pos(label, 0, row_y + 3);
        lv_obj_set_style_text_color(label, lv_color_black(), LV_PART_MAIN);

        lv_obj_t *bar = lv_bar_create(mic_meter);
        mic_bars[mic] = bar;
        lv_obj_remove_style_all(bar);
        lv_obj_set_pos(bar, 56, row_y);
        lv_obj_set_size(bar, 296, 24);
        lv_obj_set_style_bg_color(bar, lv_color_white(), LV_PART_MAIN);
        lv_obj_set_style_bg_opa(bar, LV_OPA_COVER, LV_PART_MAIN);
        lv_obj_set_style_border_color(bar, lv_color_black(), LV_PART_MAIN);
        lv_obj_set_style_border_width(bar, 2, LV_PART_MAIN);
        lv_obj_set_style_pad_all(bar, 3, LV_PART_MAIN);
        lv_obj_set_style_bg_color(bar, lv_color_black(), LV_PART_INDICATOR);
        lv_obj_set_style_bg_opa(bar, LV_OPA_COVER, LV_PART_INDICATOR);
        lv_bar_set_range(bar, meter_min_dbfs, 0);
        lv_bar_set_value(bar, meter_min_dbfs, LV_ANIM_OFF);
    }
    lv_obj_add_flag(mic_meter, LV_OBJ_FLAG_HIDDEN);

    mic_levels_queue = xQueueCreate(1, sizeof(MicLevels));
    ESP_ERROR_CHECK(mic_levels_queue ? ESP_OK : ESP_ERR_NO_MEM);
    mic_meter_timer = lv_timer_create(UpdateMicBars, meter_refresh_ms, NULL);
    ESP_ERROR_CHECK(mic_meter_timer ? ESP_OK : ESP_ERR_NO_MEM);
    lv_timer_pause(mic_meter_timer);
}

static void SetTestLabel(lv_obj_t *label, const char *text)
{
    if (Lvgl_lock(-1)) {
        lv_label_set_text(label, text);
        Lvgl_unlock();
    }
}

static void SetAudioStatus(const char *zh, const char *en, bool recording = false)
{
    if (Lvgl_lock(-1)) {
        lv_label_set_text(init_ui.screen_label_15, zh);
        lv_label_set_text(init_ui.screen_label_17, en);
        if (recording) {
            xQueueReset(mic_levels_queue);
            for (lv_obj_t *bar : mic_bars) {
                lv_bar_set_value(bar, meter_min_dbfs, LV_ANIM_OFF);
            }
            lv_obj_clear_flag(mic_meter, LV_OBJ_FLAG_HIDDEN);
            lv_timer_reset(mic_meter_timer);
            lv_timer_resume(mic_meter_timer);
        } else {
            lv_timer_pause(mic_meter_timer);
            lv_obj_add_flag(mic_meter, LV_OBJ_FLAG_HIDDEN);
        }
        Lvgl_unlock();
        Lvgl_wake();
    }
}

static int MicLevelDbfs(const int16_t *pcm, int mic)
{
    int64_t sum = 0;
    int64_t sum_squares = 0;
    for (int frame = 0; frame < meter_frames; ++frame) {
        int32_t sample = pcm[frame * audio_channels + mic];
        sum += sample;
        sum_squares += sample * sample;
    }

    // Divide the AC mean-square level by the full-scale mean-square level.
    const int64_t ac_energy = sum_squares * meter_frames - sum * sum;
    const float scale = 32768.0f * meter_frames;
    const float power = static_cast<float>(ac_energy) / (scale * scale);
    return lroundf(10.0f * log10f(fmaxf(power, 1.0e-6f)));
}

static bool RecordWithMicMeter()
{
    SetAudioStatus("正在录音", "Recording...", true);
    MicLevels levels = {{meter_min_dbfs, meter_min_dbfs}};
    for (int offset = 0; offset < record_frames; offset += meter_frames) {
        int16_t *window = audio_ptr + offset * audio_channels;
        const int bytes = meter_frames * audio_channels * sizeof(*window);
        const int result = codecport->CodecPort_EchoRead(window, bytes);
        if (result != ESP_CODEC_DEV_OK) {
            ESP_LOGE(TAG, "Recording read failed at frame %d (%d)", offset, result);
            SetAudioStatus("录音", "Rec Error");
            return false;
        }

        // Keep short sounds visible across UI ticks. Only the fall is limited.
        for (int mic = 0; mic < audio_channels; ++mic) {
            const int level = MicLevelDbfs(window, mic);
            const int released = levels.dbfs[mic] - meter_release_db;
            levels.dbfs[mic] = level > released ? level : released;
        }
        xQueueOverwrite(mic_levels_queue, &levels);
    }
    SetAudioStatus("录音完成", "Rec Done");
    return true;
}

void Lvgl_Cont1Task(void *arg) {
    if (Lvgl_lock(-1)) {
        lv_obj_clear_flag(init_ui.screen_label_1, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(init_ui.screen_label_2, LV_OBJ_FLAG_HIDDEN);
        Lvgl_unlock();
    }
    vTaskDelay(pdMS_TO_TICKS(1500));
    if (Lvgl_lock(-1)) {
        lv_obj_clear_flag(init_ui.screen_label_2, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(init_ui.screen_label_1, LV_OBJ_FLAG_HIDDEN);
        Lvgl_unlock();
    }
    vTaskDelay(pdMS_TO_TICKS(1500));
    if (Lvgl_lock(-1)) {
        lv_obj_clear_flag(init_ui.screen_cont_2, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(init_ui.screen_cont_1, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(init_ui.screen_cont_3, LV_OBJ_FLAG_HIDDEN);
        Lvgl_unlock();
    }
    vTaskDelete(NULL); 
}

void Lvgl_UserTask(void *arg) {
    uint32_t times = 0;
    uint32_t adc_time = 0;
    uint32_t rtc_time = 0;
    uint32_t shtc3_time = 0;
    char lvgl_buffer[30] = {""};
    for(;;) {
        if(times - adc_time == 10) {
            adc_time = times;
            uint8_t level = Adc_GetBatteryLevel();
            snprintf(lvgl_buffer,30,"%d%%",level);
            SetTestLabel(init_ui.screen_label_7, lvgl_buffer);
        }
        if(times - rtc_time == 5) {
            rtc_time = times;
            rtcTimeStruct_t timerData;
            Rtc_GetTime(&timerData);
            snprintf(lvgl_buffer,30,"%02d",timerData.minute);
            SetTestLabel(init_ui.screen_label_3, lvgl_buffer);
            snprintf(lvgl_buffer,30,"%02d",timerData.second);
            SetTestLabel(init_ui.screen_label_4, lvgl_buffer);
        }
        if(times - shtc3_time == 25)
        {
            shtc3_time = times;
            float rh,temp;
            shtc3port->Shtc3_ReadTempHumi(&temp,&rh);
            snprintf(lvgl_buffer,30,"%d%%",(int)rh);
            SetTestLabel(init_ui.screen_label_11, lvgl_buffer);
            snprintf(lvgl_buffer,30,"%d°",(int)temp);
            SetTestLabel(init_ui.screen_label_12, lvgl_buffer);
        }
        vTaskDelay(pdMS_TO_TICKS(200));
        times++;
    }
}

void Lvgl_SDcardTask(void *arg) {
    const char *str_write = "waveshare.com";
    char str_read[20] = {""};
    if(0 == sdcardPort->SDPort_GetStatus()) {
        SetTestLabel(init_ui.screen_label_6, "No Card");
    } else {
        sdcardPort->SDPort_WriteFile("/sdcard/sdcard.txt",str_write,strlen(str_write));
        sdcardPort->SDPort_ReadFile("/sdcard/sdcard.txt",(uint8_t *)str_read,NULL);
        if(!strcmp(str_write,str_read)) {
            SetTestLabel(init_ui.screen_label_6, "passed");
        } else {
            SetTestLabel(init_ui.screen_label_6, "failed");
        }
    }
    vTaskDelete(NULL);
}

void Lvgl_WfifBleScanTask(void *srg) {
    char send_lvgl[10] = {""};
    uint8_t ble_scan_count = 0;
    uint8_t ble_mac[6];
    EventBits_t even = xEventGroupWaitBits(wifi_even_,0x02,pdTRUE,pdTRUE,pdMS_TO_TICKS(30000)); 
    espwifi_deinit(); //释放WIFI
    ble_scan_prepare();
    ble_stack_init();
    ble_scan_start();
    for(;xQueueReceive(ble_queue,ble_mac,3500) == pdTRUE;) {
        ble_scan_count++;
        if(ble_scan_count >= 20)
        break;
        vTaskDelay(pdMS_TO_TICKS(30));
    }
    if(get_bit_data(even,1)) {
        snprintf(send_lvgl,9,"%d",user_esp_bsp.apNum);
        SetTestLabel(init_ui.screen_label_14, send_lvgl);
    } else {
        SetTestLabel(init_ui.screen_label_14, "P");
    }
    snprintf(send_lvgl,10,"%d",ble_scan_count);
    SetTestLabel(init_ui.screen_label_13, send_lvgl);
    ble_stack_deinit();    //释放BLE
    vTaskDelete(NULL);
}

void BOOT_LoopTask(void *arg) {
    bool is_cont4en = 0;
    for(;;) {
        EventBits_t even = xEventGroupWaitBits(BootButtonGroups,(0x01 | 0x02 | 0x04),pdTRUE,pdFALSE,pdMS_TO_TICKS(2000));
        if(even & 0x04) {
            if (Lvgl_lock(-1)) {
                is_cont4en = !is_cont4en;
                lv_obj_clear_flag(is_cont4en ? init_ui.screen_cont_4 : init_ui.screen_cont_2, LV_OBJ_FLAG_HIDDEN);
                lv_obj_add_flag(is_cont4en ? init_ui.screen_cont_2 : init_ui.screen_cont_4, LV_OBJ_FLAG_HIDDEN);
                lv_obj_add_flag(init_ui.screen_cont_1, LV_OBJ_FLAG_HIDDEN);
                lv_obj_add_flag(init_ui.screen_cont_3, LV_OBJ_FLAG_HIDDEN);
                Lvgl_unlock();
            }
        } else if(even & 0x01) {
            xEventGroupSetBits(CodecGroups,0x02);
        } else if(even & 0x02) {
            xEventGroupSetBits(CodecGroups,0x01);
        }
    }
}

void KEY_LoopTask(void *arg) {
    bool is_cont3en = 0;
    for(;;) {
        EventBits_t even = xEventGroupWaitBits(GP18ButtonGroups,(0x01 | 0x02 | 0x04),pdTRUE,pdFALSE,pdMS_TO_TICKS(2000));
        if(even & 0x01) {
            is_Music = false;
        } else if(even & 0x02) {
            is_Music = true;
            xEventGroupSetBits(CodecGroups,0x04);
        } else if(even & 0x04) {
            if (Lvgl_lock(-1)) {
                is_cont3en = !is_cont3en;
                lv_obj_clear_flag(is_cont3en ? init_ui.screen_cont_3 : init_ui.screen_cont_2, LV_OBJ_FLAG_HIDDEN);
                lv_obj_add_flag(is_cont3en ? init_ui.screen_cont_2 : init_ui.screen_cont_3, LV_OBJ_FLAG_HIDDEN);
                lv_obj_add_flag(init_ui.screen_cont_1, LV_OBJ_FLAG_HIDDEN);
                lv_obj_add_flag(init_ui.screen_cont_4, LV_OBJ_FLAG_HIDDEN);
                Lvgl_unlock();
            }
        }
    }
}

void Codec_LoopTask(void *arg) {
    bool recording_ready = false;
    for(;;) {
        EventBits_t even = xEventGroupWaitBits(CodecGroups,(0x01 | 0x02 | 0x04),pdTRUE,pdFALSE,pdMS_TO_TICKS(8 * 1000));
		if(even & 0x01)
		{
            recording_ready = RecordWithMicMeter();
		}
		else if(even & 0x02)
		{
            if (recording_ready) {
                recording_ready = false;
                SetAudioStatus("正在播放", "Playing...");
                codecport->CodecPort_PlayWrite(audio_ptr, record_bytes);
                SetAudioStatus("播放完成", "Play Done");
            }
		}
		else if(even & 0x04)
		{
            SetAudioStatus("正在播放音乐", "Play Music");
			codecport->CodecPort_SetSpeakerVol(90);
			uint32_t bytes_sizt;
			size_t bytes_write = 0;
			uint8_t *data_ptr = codecport->CodecPort_GetPcmData(&bytes_sizt);
			while (bytes_write < bytes_sizt)
            {
                codecport->CodecPort_PlayWrite(data_ptr, 256);
                data_ptr += 256;
                bytes_write += 256;
				if(!is_Music)
				break;
            }
			codecport->CodecPort_SetSpeakerVol(100);
            SetAudioStatus("播放完成", "Play Done");
		}
		else
		{
            SetAudioStatus("等待操作", "Idle");
		}
    }
}

void UserApp_AppInit() {
    audio_ptr = static_cast<int16_t *>(heap_caps_malloc(record_bytes, MALLOC_CAP_SPIRAM));
    assert(audio_ptr);
    sdcardPort = new CustomSDPort("/sdcard");
    Adc_PortInit();
    Custom_ButtonInit();
    Rtc_Setup(&I2cbus,0x51);
    Rtc_SetTime(2026,1,5,14,30,30);
    shtc3port = new Shtc3Port(I2cbus);
    espwifi_init();
    CodecGroups = xEventGroupCreate();
    codecport = new CodecPort(I2cbus,"S3_RLCD_4_2");
    codecport->CodecPort_SetInfo("es8311 & es7210", 1, sample_rate, audio_channels, 16);
    codecport->CodecPort_SetSpeakerVol(100);
    codecport->CodecPort_SetMicGain(35);
}

void UserApp_UiInit() {
    setup_ui(&init_ui);
    CreateMicMeter();
    lv_label_set_text(init_ui.screen_label_8, "ON");
    lv_label_set_text(init_ui.screen_label_15, "等待操作");
}

void UserApp_TaskInit() {
    xTaskCreatePinnedToCore(Lvgl_Cont1Task, "Lvgl_Cont1Task", 4 * 1024, NULL, 2, NULL,1);
    xTaskCreatePinnedToCore(Lvgl_UserTask, "Lvgl_UserTask", 5 * 1024, NULL, 2, NULL,1);
    xTaskCreatePinnedToCore(Lvgl_SDcardTask, "Lvgl_SDcardTask", 4 * 1024, NULL, 2, NULL,1);
    xTaskCreatePinnedToCore(Lvgl_WfifBleScanTask, "Lvgl_WfifBleScanTask", 4 * 1024, NULL, 2, NULL,1);
    xTaskCreatePinnedToCore(BOOT_LoopTask, "BOOT_LoopTask", 4 * 1024, NULL, 2, NULL,1);
    xTaskCreatePinnedToCore(KEY_LoopTask, "KEY_LoopTask", 4 * 1024, NULL, 2, NULL,1);
    xTaskCreatePinnedToCore(Codec_LoopTask, "Codec_LoopTask", 4 * 1024, NULL, 4, NULL,1);
}
