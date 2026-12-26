#include "application.h"
#include "assets/lang_config.h"
#include "button.h"
#include "codecs/no_audio_codec.h"
#include "config.h"
#include "display/oled_display.h"
#include "lamp_controller.h"
#include "led/single_led.h"
#include "mcp_server.h"
#include "system_reset.h"
#include "wifi_board.h"

#include <driver/i2c_master.h>
#include <driver/ledc.h>
#include <driver/pulse_cnt.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_log.h>

#ifdef SH1106
#include <esp_lcd_panel_sh1106.h>
#endif

#define TAG "CoffeeLabCompactWifiBoard"

class CoffeeLabCompactWifiBoard : public WifiBoard {
private:
    static constexpr auto kMotorPwmMode = LEDC_LOW_SPEED_MODE;
    static constexpr auto kMotorPwmTimer = LEDC_TIMER_0;
    static constexpr auto kMotorPwmChannel = LEDC_CHANNEL_0;
    static constexpr auto kMotorPwmResolution = LEDC_TIMER_10_BIT;
    static constexpr int kMotorPwmFrequencyHz = 20000;
    static constexpr int kFgCountLimit = 32767;

    pcnt_unit_handle_t motor_fg_unit_ = nullptr;
    i2c_master_bus_handle_t display_i2c_bus_;
    esp_lcd_panel_io_handle_t panel_io_ = nullptr;
    esp_lcd_panel_handle_t panel_ = nullptr;
    Display* display_ = nullptr;
    Button boot_button_;
    Button touch_button_;
    Button volume_up_button_;
    Button volume_down_button_;

    void InitializeDisplayI2c() {
        i2c_master_bus_config_t bus_config = {
            .i2c_port = (i2c_port_t)0,
            .sda_io_num = DISPLAY_SDA_PIN,
            .scl_io_num = DISPLAY_SCL_PIN,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .intr_priority = 0,
            .trans_queue_depth = 0,
            .flags =
                {
                    .enable_internal_pullup = 1,
                },
        };
        ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &display_i2c_bus_));
    }

    void InitializeSsd1306Display() {
        // SSD1306 config
        esp_lcd_panel_io_i2c_config_t io_config = {
            .dev_addr = 0x3C,
            .scl_speed_hz = 400 * 1000,
            .control_phase_bytes = 1,
            .dc_bit_offset = 6,
            .lcd_cmd_bits = 8,
            .lcd_param_bits = 8,
            .on_color_trans_done = nullptr,
            .user_ctx = nullptr,
            .flags =
                {
                    .dc_low_on_data = 0,
                    .disable_control_phase = 0,
                },
        };

        ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c(display_i2c_bus_, &io_config, &panel_io_));

        ESP_LOGI(TAG, "Install SSD1306 driver");
        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = GPIO_NUM_NC;
        panel_config.bits_per_pixel = 1;

        esp_lcd_panel_ssd1306_config_t ssd1306_config = {
            .height = static_cast<uint8_t>(DISPLAY_HEIGHT),
        };
        panel_config.vendor_config = &ssd1306_config;

#ifdef SH1106
        ESP_ERROR_CHECK(esp_lcd_new_panel_sh1106(panel_io_, &panel_config, &panel_));
#else
        ESP_ERROR_CHECK(esp_lcd_new_panel_ssd1306(panel_io_, &panel_config, &panel_));
#endif
        ESP_LOGI(TAG, "SSD1306 driver installed");

        // Reset the display
        ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_));
        if (esp_lcd_panel_init(panel_) != ESP_OK) {
            ESP_LOGE(TAG, "Failed to initialize display");
            display_ = new NoDisplay();
            return;
        }
        ESP_ERROR_CHECK(esp_lcd_panel_invert_color(panel_, false));

        // Set the display to on
        ESP_LOGI(TAG, "Turning display on");
        ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_, true));

        display_ = new OledDisplay(panel_io_, panel_, DISPLAY_WIDTH, DISPLAY_HEIGHT,
                                   DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);
    }

    void InitializeButtons() {
        boot_button_.OnClick([this]() {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting) {
                EnterWifiConfigMode();
                return;
            }
            app.ToggleChatState();
        });
        touch_button_.OnPressDown([this]() { Application::GetInstance().StartListening(); });
        touch_button_.OnPressUp([this]() { Application::GetInstance().StopListening(); });

        volume_up_button_.OnClick([this]() {
            auto codec = GetAudioCodec();
            auto volume = codec->output_volume() + 10;
            if (volume > 100) {
                volume = 100;
            }
            codec->SetOutputVolume(volume);
            GetDisplay()->ShowNotification(Lang::Strings::VOLUME + std::to_string(volume));
        });

        volume_up_button_.OnLongPress([this]() {
            GetAudioCodec()->SetOutputVolume(100);
            GetDisplay()->ShowNotification(Lang::Strings::MAX_VOLUME);
        });

        volume_down_button_.OnClick([this]() {
            auto codec = GetAudioCodec();
            auto volume = codec->output_volume() - 10;
            if (volume < 0) {
                volume = 0;
            }
            codec->SetOutputVolume(volume);
            GetDisplay()->ShowNotification(Lang::Strings::VOLUME + std::to_string(volume));
        });

        volume_down_button_.OnLongPress([this]() {
            GetAudioCodec()->SetOutputVolume(0);
            GetDisplay()->ShowNotification(Lang::Strings::MUTED);
        });
    }

    void InitializeMotor() {
        // High turns on the external MOSFET and pulls the driver's reverse input low.
        ESP_ERROR_CHECK(gpio_set_level(MOTOR_REVERSE_GPIO, 0));
        ESP_ERROR_CHECK(gpio_set_direction(MOTOR_REVERSE_GPIO, GPIO_MODE_OUTPUT));

        ledc_timer_config_t timer = {};
        timer.speed_mode = kMotorPwmMode;
        timer.duty_resolution = kMotorPwmResolution;
        timer.timer_num = kMotorPwmTimer;
        timer.freq_hz = kMotorPwmFrequencyHz;
        timer.clk_cfg = LEDC_AUTO_CLK;
        ESP_ERROR_CHECK(ledc_timer_config(&timer));

        ledc_channel_config_t pwm = {};
        pwm.gpio_num = MOTOR_PWM_GPIO;
        pwm.speed_mode = kMotorPwmMode;
        pwm.channel = kMotorPwmChannel;
        pwm.timer_sel = kMotorPwmTimer;
        pwm.duty = 0;
        ESP_ERROR_CHECK(ledc_channel_config(&pwm));

        pcnt_unit_config_t unit = {};
        unit.clk_src = PCNT_CLK_SRC_DEFAULT;
        unit.low_limit = -kFgCountLimit;
        unit.high_limit = kFgCountLimit;
        unit.flags.accum_count = true;
        ESP_ERROR_CHECK(pcnt_new_unit(&unit, &motor_fg_unit_));

        pcnt_chan_config_t fg = {};
        fg.edge_gpio_num = MOTOR_FG_GPIO;
        fg.level_gpio_num = -1;
        pcnt_channel_handle_t fg_channel = nullptr;
        ESP_ERROR_CHECK(pcnt_new_channel(motor_fg_unit_, &fg, &fg_channel));
        ESP_ERROR_CHECK(pcnt_channel_set_edge_action(fg_channel, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                                     PCNT_CHANNEL_EDGE_ACTION_HOLD));
        ESP_ERROR_CHECK(gpio_set_pull_mode(MOTOR_FG_GPIO, GPIO_PULLDOWN_ONLY));
        ESP_ERROR_CHECK(pcnt_unit_add_watch_point(motor_fg_unit_, unit.high_limit));
        ESP_ERROR_CHECK(pcnt_unit_enable(motor_fg_unit_));
        ESP_ERROR_CHECK(pcnt_unit_clear_count(motor_fg_unit_));
        ESP_ERROR_CHECK(pcnt_unit_start(motor_fg_unit_));
    }

    void InitializeTools() {
        static LampController lamp(LAMP_GPIO);
        auto& mcp = McpServer::GetInstance();
        mcp.AddTool(
            "self.motor.set_reverse", "Select motor direction after the motor has stopped.",
            PropertyList({Property("reverse", kPropertyTypeBoolean)}),
            [](const PropertyList& properties) -> ToolResult {
                if (ledc_get_duty(kMotorPwmMode, kMotorPwmChannel) != 0) {
                    return std::unexpected("Set motor PWM to 0% and wait for the motor to stop.");
                }
                auto err = gpio_set_level(MOTOR_REVERSE_GPIO, properties["reverse"].value<bool>());
                if (err != ESP_OK) {
                    return std::unexpected(esp_err_to_name(err));
                }
                return ReturnValue(true);
            });
        mcp.AddTool("self.motor.set_pwm",
                    "Set the motor PWM duty cycle from 0 (off) to 100 percent.",
                    PropertyList({Property("percent", kPropertyTypeInteger, 0, 100)}),
                    [](const PropertyList& properties) -> ToolResult {
                        const int percent = properties["percent"].value<int>();
                        constexpr uint32_t max_duty = (1U << kMotorPwmResolution) - 1;
                        const uint32_t duty = (max_duty * percent + 50) / 100;
                        // MCP calls run on the application task and serialize duty changes.
                        auto err = ledc_set_duty(kMotorPwmMode, kMotorPwmChannel, duty);
                        if (err == ESP_OK) {
                            err = ledc_update_duty(kMotorPwmMode, kMotorPwmChannel);
                        }
                        if (err != ESP_OK) {
                            return std::unexpected(esp_err_to_name(err));
                        }
                        return ReturnValue(true);
                    });
        mcp.AddTool("self.motor.get_fg_pulse_count",
                    "Read the cumulative FG rising-edge count since boot.", PropertyList(),
                    [this](const PropertyList&) -> ToolResult {
                        int count = 0;
                        auto err = pcnt_unit_get_count(motor_fg_unit_, &count);
                        if (err != ESP_OK) {
                            return std::unexpected(esp_err_to_name(err));
                        }
                        return ReturnValue(count);
                    });
    }

public:
    CoffeeLabCompactWifiBoard()
        : boot_button_(BOOT_BUTTON_GPIO),
          touch_button_(TOUCH_BUTTON_GPIO),
          volume_up_button_(VOLUME_UP_BUTTON_GPIO),
          volume_down_button_(VOLUME_DOWN_BUTTON_GPIO) {
        InitializeMotor();
        InitializeDisplayI2c();
        InitializeSsd1306Display();
        InitializeButtons();
        InitializeTools();
    }

    virtual Led* GetLed() override {
        static SingleLed led(BUILTIN_LED_GPIO);
        return &led;
    }

    virtual AudioCodec* GetAudioCodec() override {
#ifdef AUDIO_I2S_METHOD_SIMPLEX
        static NoAudioCodecSimplex audio_codec(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
                                               AUDIO_I2S_SPK_GPIO_BCLK, AUDIO_I2S_SPK_GPIO_LRCK,
                                               AUDIO_I2S_SPK_GPIO_DOUT, AUDIO_I2S_MIC_GPIO_SCK,
                                               AUDIO_I2S_MIC_GPIO_WS, AUDIO_I2S_MIC_GPIO_DIN);
#else
        static NoAudioCodecDuplex audio_codec(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
                                              AUDIO_I2S_GPIO_BCLK, AUDIO_I2S_GPIO_WS,
                                              AUDIO_I2S_GPIO_DOUT, AUDIO_I2S_GPIO_DIN);
#endif
        return &audio_codec;
    }

    virtual Display* GetDisplay() override { return display_; }
};

DECLARE_BOARD(CoffeeLabCompactWifiBoard);
