#include "application.h"
#include "assets/lang_config.h"
#include "button.h"
#include "codecs/no_audio_codec.h"
#include "config.h"
#include "display/oled_display.h"
#include "lamp_controller.h"
#include "led/single_led.h"
#include "mcp_server.h"
#include "motor_speed_controller.h"
#include "system_reset.h"
#include "wifi_board.h"

#include <driver/i2c_master.h>
#include <driver/ledc.h>
#include <driver/pulse_cnt.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_log.h>
#include <esp_timer.h>

#include <algorithm>
#include <cinttypes>
#include <cmath>
#include <mutex>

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
    static constexpr uint32_t kMotorMaxDuty = (1U << kMotorPwmResolution) - 1;
    static constexpr int kFgCountLimit = 32767;
    static constexpr int kFgPulsesPerOutputRevolution =
        MOTOR_FG_PULSES_PER_ROTOR_REVOLUTION * MOTOR_ROTOR_REVOLUTIONS_PER_OUTPUT_REVOLUTION;
    static constexpr int64_t kMotorControlIntervalUs = 100000;
    static constexpr int64_t kMotorControlTimeoutUs = 500000;
    static constexpr int64_t kMotorLogIntervalUs = 1000000;
    static constexpr int64_t kFgStartupTimeoutUs = 3000000;
    static constexpr int64_t kFgRunningTimeoutUs = 800000;
    static constexpr int64_t kMotorStopWaitUs = 1000000;
    static constexpr float kSpeedFilterTimeConstantS = 0.25f;
    static_assert(kFgPulsesPerOutputRevolution > 0);

    std::mutex motor_mutex_;
    MotorSpeedController motor_speed_;
    pcnt_unit_handle_t motor_fg_unit_ = nullptr;
    esp_timer_handle_t motor_control_timer_ = nullptr;
    const char* motor_fault_ = nullptr;
    uint32_t motor_duty_ = 0;
    float measured_rpm_ = 0.0f;
    int64_t motor_drive_started_us_ = 0;
    int64_t motor_drive_stopped_us_ = 0;
    int64_t last_fg_sample_us_ = 0;
    int64_t last_fg_edge_us_ = 0;
    int64_t last_fg_log_us_ = 0;
    uint32_t last_fg_count_ = 0;
    uint32_t last_fg_log_count_ = 0;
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
        // 设置电机正反转，换向前需要电机停下来，可以做个加减速曲线  GPIO-8
        ESP_ERROR_CHECK(gpio_set_level(MOTOR_REVERSE_GPIO, 0));
        ESP_ERROR_CHECK(gpio_set_direction(MOTOR_REVERSE_GPIO, GPIO_MODE_OUTPUT));

        // PWM GPIO-10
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

        // 转速读取引脚  GPIO-9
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

        const int64_t now_us = esp_timer_get_time();
        last_fg_sample_us_ = now_us;
        last_fg_edge_us_ = now_us;
        last_fg_log_us_ = now_us;
        motor_drive_stopped_us_ = now_us;
        esp_timer_create_args_t control_timer = {};
        control_timer.callback = [](void* arg) {
            static_cast<CoffeeLabCompactWifiBoard*>(arg)->UpdateMotorSpeed();
        };
        control_timer.arg = this;
        control_timer.name = "motor_speed";
        control_timer.skip_unhandled_events = true;
        ESP_ERROR_CHECK(esp_timer_create(&control_timer, &motor_control_timer_));
        ESP_ERROR_CHECK(esp_timer_start_periodic(motor_control_timer_, kMotorControlIntervalUs));
    }

    void StopMotorOnFault(const char* fault, int64_t now_us) {
        if (motor_fault_ != nullptr) {
            return;
        }
        motor_fault_ = fault;
        motor_speed_ = {};
        const auto err = ledc_stop(kMotorPwmMode, kMotorPwmChannel, 0);
        if (err == ESP_OK) {
            motor_duty_ = 0;
            motor_drive_stopped_us_ = now_us;
        }
        ESP_LOGE(TAG, "Motor fault: %s; PWM stop: %s", fault, esp_err_to_name(err));
    }

    void ApplyMotorDuty(uint32_t duty, int64_t now_us) {
        if (duty == motor_duty_) {
            return;
        }
        if (ledc_set_duty(kMotorPwmMode, kMotorPwmChannel, duty) != ESP_OK ||
            ledc_update_duty(kMotorPwmMode, kMotorPwmChannel) != ESP_OK) {
            StopMotorOnFault("PWM update failed", now_us);
            return;
        }
        if (motor_duty_ == 0) {
            motor_drive_started_us_ = now_us;
        } else if (duty == 0) {
            motor_drive_stopped_us_ = now_us;
        }
        motor_duty_ = duty;
    }

    void UpdateMotorSpeed() {
        // MCP runs on the application task. Neither task waits for the other.
        std::unique_lock lock(motor_mutex_, std::try_to_lock);
        if (!lock.owns_lock()) {
            return;
        }
        int count = 0;
        const int64_t now_us = esp_timer_get_time();
        if (pcnt_unit_get_count(motor_fg_unit_, &count) != ESP_OK) {
            StopMotorOnFault("FG read failed", now_us);
            return;
        }
        const int64_t elapsed_us = now_us - last_fg_sample_us_;
        if (elapsed_us <= 0) {
            return;
        }

        const auto total = static_cast<uint32_t>(count);
        const uint32_t pulses = total - last_fg_count_;
        last_fg_sample_us_ = now_us;
        last_fg_count_ = total;
        if (pulses != 0) {
            last_fg_edge_us_ = now_us;
        }

        const float elapsed_s = elapsed_us / 1000000.0f;
        const float sample_rpm = (pulses * 60.0f) / (kFgPulsesPerOutputRevolution * elapsed_s);
        measured_rpm_ +=
            (sample_rpm - measured_rpm_) * (elapsed_s / (kSpeedFilterTimeConstantS + elapsed_s));

        if (motor_duty_ != 0) {
            const bool startup = last_fg_edge_us_ <= motor_drive_started_us_;
            const int64_t last_feedback_us = startup ? motor_drive_started_us_ : last_fg_edge_us_;
            const int64_t timeout_us = startup ? kFgStartupTimeoutUs : kFgRunningTimeoutUs;
            if (elapsed_us > kMotorControlTimeoutUs) {
                StopMotorOnFault("speed control update timed out", now_us);
            } else if (now_us - last_feedback_us >= timeout_us) {
                StopMotorOnFault("no FG pulses while motor drive is active", now_us);
            }
        }
        if (motor_fault_ == nullptr) {
            const float duty = motor_speed_.Update(measured_rpm_, std::min(elapsed_s, 0.2f));
            ApplyMotorDuty(static_cast<uint32_t>(std::lround(duty * kMotorMaxDuty)), now_us);
        }

        if (now_us - last_fg_log_us_ >= kMotorLogIntervalUs) {
            const uint32_t log_pulses = total - last_fg_log_count_;
            const double frequency = log_pulses * 1000000.0 / (now_us - last_fg_log_us_);
            last_fg_log_us_ = now_us;
            last_fg_log_count_ = total;
            const float measured_rpm = measured_rpm_;
            const int target_rpm = motor_speed_.target_rpm();
            const float reference_rpm = motor_speed_.reference_rpm();
            const double duty_percent = motor_duty_ * 100.0 / kMotorMaxDuty;
            lock.unlock();
            ESP_LOGI(TAG,
                     "GPIO%d FG: %.1f Hz, output shaft: %.1f RPM, target: %d RPM, ramp: %.1f RPM, "
                     "duty: %.1f%% (pulses=%" PRIu32 ", total=%" PRIu32 ")",
                     MOTOR_FG_GPIO, frequency, measured_rpm, target_rpm, reference_rpm,
                     duty_percent, log_pulses, total);
        }
    }

    ToolResult SetMotorSpeed(int rpm) {
        const std::unique_lock lock(motor_mutex_, std::try_to_lock);
        if (!lock.owns_lock()) {
            return std::unexpected("Motor controller is busy. Retry the speed command.");
        }
        if (motor_fault_ != nullptr) {
            if (rpm != 0) {
                return std::unexpected(std::string(motor_fault_) +
                                       ". Check the motor and FG, then send 0 RPM to reset.");
            }
            const auto err = ledc_stop(kMotorPwmMode, kMotorPwmChannel, 0);
            if (err != ESP_OK) {
                return std::unexpected(esp_err_to_name(err));
            }
            motor_duty_ = 0;
            motor_drive_stopped_us_ = esp_timer_get_time();
            motor_fault_ = nullptr;
        }
        motor_speed_.SetTarget(rpm);
        return ReturnValue(rpm);
    }

    ToolResult SetMotorReverse(bool reverse) {
        const std::unique_lock lock(motor_mutex_, std::try_to_lock);
        if (!lock.owns_lock()) {
            return std::unexpected("Motor controller is busy. Retry the direction command.");
        }
        int count = 0;
        const auto err = pcnt_unit_get_count(motor_fg_unit_, &count);
        if (err != ESP_OK) {
            return std::unexpected(esp_err_to_name(err));
        }
        const int64_t now_us = esp_timer_get_time();
        if (motor_fault_ != nullptr || motor_speed_.target_rpm() != 0 ||
            motor_speed_.reference_rpm() != 0.0f || motor_duty_ != 0 ||
            static_cast<uint32_t>(count) != last_fg_count_ ||
            now_us - last_fg_edge_us_ < kMotorStopWaitUs ||
            now_us - motor_drive_stopped_us_ < kMotorStopWaitUs) {
            return std::unexpected(
                "Set 0 RPM and wait for the output shaft to stop before reversing.");
        }
        const auto direction_err = gpio_set_level(MOTOR_REVERSE_GPIO, reverse);
        if (direction_err != ESP_OK) {
            return std::unexpected(esp_err_to_name(direction_err));
        }
        return ReturnValue(true);
    }

    void InitializeTools() {
        static LampController lamp(LAMP_GPIO);
        auto& mcp = McpServer::GetInstance();
        mcp.AddTool(
            "self.motor.set_reverse",
            "Set motor direction after commanding 0 RPM and waiting for the output shaft to stop.",
            PropertyList({Property("reverse", kPropertyTypeBoolean)}),
            [this](const PropertyList& properties) -> ToolResult {
                return SetMotorReverse(properties["reverse"].value<bool>());
            });
        mcp.AddTool("self.motor.set_speed",
                    "Set the motor output shaft target speed in revolutions per minute (RPM). "
                    "Use this for spoken speed requests. Set 0 RPM to ramp down and stop.",
                    PropertyList({Property("rpm", kPropertyTypeInteger, 0, MOTOR_MAX_OUTPUT_RPM)}),
                    [this](const PropertyList& properties) -> ToolResult {
                        return SetMotorSpeed(properties["rpm"].value<int>());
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
