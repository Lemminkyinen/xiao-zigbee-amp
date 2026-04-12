#include "driver/gpio.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_zb_amp.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "ha/esp_zigbee_ha_standard.h"
#include "nvs_flash.h"
#include "zcl_utility.h"

#if !defined ZB_ED_ROLE
#error Define ZB_ED_ROLE in idf.py menuconfig to compile amplifier switch (End Device) source code.
#endif

#define AMP_DEFAULT_ON true
#define AMP_CTRL_GPIO GPIO_NUM_2
#define WIFI_ENABLE_GPIO GPIO_NUM_3
#define WIFI_ANT_CONF_GPIO GPIO_NUM_14
#define USER_LED_GPIO GPIO_NUM_15

static const char *TAG = "ESP_ZB_AMP";

typedef enum
{
    LED_STATE_AMP_OFF = 0,
    LED_STATE_AMP_ON = 1,
} led_state_t;

static void user_led_set_raw(bool on)
{
    // LED on when GPIO15 is LOW (active low)
    gpio_set_level(USER_LED_GPIO, on ? 0 : 1);
}

static void led_apply_state(led_state_t state)
{
    switch (state)
    {
    case LED_STATE_AMP_OFF:
        user_led_set_raw(false);
        break;
    case LED_STATE_AMP_ON:
        user_led_set_raw(true);
        break;
    }
}

void configure_external_antenna()
{
    // https://wiki.seeedstudio.com/xiao_esp32c6_getting_started/#hardware-overview
    ESP_LOGI(TAG, "Configuring to use external antenna");
    gpio_set_direction(WIFI_ENABLE_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_level(WIFI_ENABLE_GPIO, 0);
    vTaskDelay(pdMS_TO_TICKS(100));
    gpio_set_direction(WIFI_ANT_CONF_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_level(WIFI_ANT_CONF_GPIO, 1);
    ESP_LOGI(TAG, "External antenna in use");
}

void configure_user_led()
{
    ESP_LOGI(TAG, "Configuring user led");
    gpio_config_t io_conf = {
        .pin_bit_mask = 1ULL << USER_LED_GPIO,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_conf);

    // turn LED off initially (active low)
    gpio_set_level(USER_LED_GPIO, 1);
    ESP_LOGI(TAG, "User led configured");
}

void amp_driver_set_power(bool power_on)
{
    int transistor_on = power_on ? 0 : 1;
    gpio_set_level(AMP_CTRL_GPIO, transistor_on);
}

static esp_err_t deferred_driver_init(void)
{
    gpio_config_t io_conf = {0};
    io_conf.pin_bit_mask = 1ULL << AMP_CTRL_GPIO;
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.intr_type = GPIO_INTR_DISABLE;

    ESP_RETURN_ON_ERROR(gpio_config(&io_conf), TAG, "Failed to configure AMP_CTRL_GPIO");
    // The amplifier is ON when power is turned on
    amp_driver_set_power(AMP_DEFAULT_ON);
    led_apply_state(LED_STATE_AMP_ON);
    return ESP_OK;
}

static void bdb_start_top_level_commissioning_cb(uint8_t mode_mask)
{
    ESP_RETURN_ON_FALSE(esp_zb_bdb_start_top_level_commissioning(mode_mask) == ESP_OK, , TAG, "Failed to start Zigbee commissioning");
}

void esp_zb_app_signal_handler(esp_zb_app_signal_t *signal_struct)
{
    uint32_t *p_sg_p = signal_struct->p_app_signal;
    esp_err_t err_status = signal_struct->esp_err_status;
    esp_zb_app_signal_type_t sig_type = *p_sg_p;
    switch (sig_type)
    {
    case ESP_ZB_ZDO_SIGNAL_SKIP_STARTUP:
        ESP_LOGI(TAG, "Initialize Zigbee stack");
        esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_INITIALIZATION);
        break;
    case ESP_ZB_BDB_SIGNAL_DEVICE_FIRST_START:
    case ESP_ZB_BDB_SIGNAL_DEVICE_REBOOT:
        if (err_status == ESP_OK)
        {
            ESP_LOGI(TAG, "Deferred driver initialization %s", deferred_driver_init() ? "failed" : "successful");
            ESP_LOGI(TAG, "Device started up in %s factory-reset mode", esp_zb_bdb_is_factory_new() ? "" : "non");
            if (esp_zb_bdb_is_factory_new())
            {
                ESP_LOGI(TAG, "Start network steering");
                esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_NETWORK_STEERING);
            }
            else
            {
                ESP_LOGI(TAG, "Device rebooted");
            }
        }
        else
        {
            /* commissioning failed */
            ESP_LOGW(TAG, "Failed to initialize Zigbee stack (status: %s)", esp_err_to_name(err_status));
        }
        break;
    case ESP_ZB_BDB_SIGNAL_STEERING:
        if (err_status == ESP_OK)
        {
            esp_zb_ieee_addr_t extended_pan_id;
            esp_zb_get_extended_pan_id(extended_pan_id);
            ESP_LOGI(TAG, "Joined network successfully (Extended PAN ID: %02x:%02x:%02x:%02x:%02x:%02x:%02x:%02x, PAN ID: 0x%04hx, Channel:%d, Short Address: 0x%04hx)",
                     extended_pan_id[7], extended_pan_id[6], extended_pan_id[5], extended_pan_id[4],
                     extended_pan_id[3], extended_pan_id[2], extended_pan_id[1], extended_pan_id[0],
                     esp_zb_get_pan_id(), esp_zb_get_current_channel(), esp_zb_get_short_address());
        }
        else
        {
            ESP_LOGI(TAG, "Network steering was not successful (status: %s)", esp_err_to_name(err_status));
            esp_zb_scheduler_alarm((esp_zb_callback_t)bdb_start_top_level_commissioning_cb, ESP_ZB_BDB_MODE_NETWORK_STEERING, 1000);
        }
        break;
    default:
        ESP_LOGI(TAG, "ZDO signal: %s (0x%x), status: %s", esp_zb_zdo_signal_to_string(sig_type), sig_type,
                 esp_err_to_name(err_status));
        break;
    }
}

static esp_err_t zb_attribute_handler(const esp_zb_zcl_set_attr_value_message_t *message)
{
    esp_err_t ret = ESP_OK;
    bool amp_state = 0;

    ESP_RETURN_ON_FALSE(message, ESP_FAIL, TAG, "Empty message");
    ESP_RETURN_ON_FALSE(message->info.status == ESP_ZB_ZCL_STATUS_SUCCESS, ESP_ERR_INVALID_ARG, TAG, "Received message: error status(%d)",
                        message->info.status);
    ESP_LOGI(TAG, "Received message: endpoint(%d), cluster(0x%x), attribute(0x%x), data size(%d)", message->info.dst_endpoint, message->info.cluster,
             message->attribute.id, message->attribute.data.size);
    if (message->info.dst_endpoint == HA_ESP_LIGHT_ENDPOINT)
    {
        if (message->info.cluster == ESP_ZB_ZCL_CLUSTER_ID_ON_OFF)
        {
            if (message->attribute.id == ESP_ZB_ZCL_ATTR_ON_OFF_ON_OFF_ID && message->attribute.data.type == ESP_ZB_ZCL_ATTR_TYPE_BOOL)
            {
                amp_state = message->attribute.data.value ? *(bool *)message->attribute.data.value : amp_state;
                ESP_LOGI(TAG, "Amplifier turned %s", amp_state ? "ON" : "OFF");
                led_apply_state(amp_state ? LED_STATE_AMP_ON : LED_STATE_AMP_OFF);
                ESP_LOGI(TAG, "Led turned %s", amp_state ? "ON" : "OFF");
                amp_driver_set_power(amp_state);
            }
        }
    }
    return ret;
}

static esp_err_t zb_action_handler(esp_zb_core_action_callback_id_t callback_id, const void *message)
{
    esp_err_t ret = ESP_OK;
    switch (callback_id)
    {
    case ESP_ZB_CORE_SET_ATTR_VALUE_CB_ID:
        ret = zb_attribute_handler((esp_zb_zcl_set_attr_value_message_t *)message);
        break;
    default:
        ESP_LOGW(TAG, "Receive Zigbee action(0x%x) callback", callback_id);
        break;
    }
    return ret;
}

static void esp_zb_task(void *pvParameters)
{
    /* initialize Zigbee stack */
    esp_zb_cfg_t zb_nwk_cfg = ESP_ZB_ZED_CONFIG();
    esp_zb_init(&zb_nwk_cfg);

    esp_zb_on_off_light_cfg_t amp_cfg = ESP_ZB_DEFAULT_ON_OFF_LIGHT_CONFIG();
    amp_cfg.on_off_cfg.on_off = true;
    esp_zb_ep_list_t *amp_ep = esp_zb_on_off_light_ep_create(HA_ESP_LIGHT_ENDPOINT, &amp_cfg);

    zcl_basic_manufacturer_info_t info = {
        .manufacturer_name = ESP_MANUFACTURER_NAME,
        .model_identifier = ESP_MODEL_IDENTIFIER,
    };

    esp_zcl_utility_add_ep_basic_manufacturer_info(amp_ep, HA_ESP_LIGHT_ENDPOINT, &info);
    esp_zb_device_register(amp_ep);
    esp_zb_core_action_handler_register(zb_action_handler);
    esp_zb_set_primary_network_channel_set(ESP_ZB_PRIMARY_CHANNEL_MASK);
    ESP_ERROR_CHECK(esp_zb_start(false));
    esp_zb_stack_main_loop();
}

void app_main(void)
{
    configure_external_antenna();
    esp_zb_platform_config_t config = {
        .radio_config = ESP_ZB_DEFAULT_RADIO_CONFIG(),
        .host_config = ESP_ZB_DEFAULT_HOST_CONFIG(),
    };
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_zb_platform_config(&config));
    configure_user_led();
    xTaskCreate(esp_zb_task, "Zigbee_main", 4096, NULL, 5, NULL);
}
