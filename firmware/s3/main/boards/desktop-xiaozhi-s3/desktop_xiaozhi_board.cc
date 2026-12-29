#include <driver/i2c_master.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_log.h>
#include <atomic>
#include "application.h"
#include "button.h"
#include "chassis_link.h"
#include "chassis_voice_guide.h"
#include "config.h"
#include "desktop_audio_codec.h"
#include "display/oled_display.h"
#include "gesture_sensor.h"
#include "head_controller.h"
#include "mcp_server.h"
#include "wifi_board.h"
#if CONFIG_OLED_SH1106_128X64
#include <esp_lcd_panel_sh1106.h>
#endif

namespace {
constexpr char kTag[] = "DesktopXiaozhi";
}

class DesktopXiaozhiBoard : public WifiBoard {
private:
    Button boot_button_;
    i2c_master_bus_handle_t shared_i2c_ = nullptr;
    Display* display_ = nullptr;
    ChassisLink chassis_;
    ChassisVoiceGuide chassis_voice_;
    GestureSensor gesture_;
    HeadController head_;
    std::atomic_bool notification_pending_ = false;

    void InitializeSafePins() {
        // Boot high-Z. The chassis worker may acquire B1-B4 only after C3 removal detection.
        gpio_config_t shared = {};
        shared.pin_bit_mask = MAGNETIC_C3_GPIO_MASK | RANGE_XSHUT_MASK;
        shared.mode = GPIO_MODE_INPUT;
        shared.pull_up_en = GPIO_PULLUP_DISABLE;
        shared.pull_down_en = GPIO_PULLDOWN_DISABLE;
        shared.intr_type = GPIO_INTR_DISABLE;
        ESP_ERROR_CHECK(gpio_config(&shared));
        gpio_config_t presence = {};
        presence.pin_bit_mask = 1ULL << BODY_PRESENT_GPIO;
        presence.mode = GPIO_MODE_INPUT;
        presence.pull_down_en = GPIO_PULLDOWN_ENABLE;
        ESP_ERROR_CHECK(gpio_config(&presence));
        // No servo PWM is emitted until its mechanical travel is calibrated.
        gpio_set_level(GPIO_NUM_12, 0);
        gpio_set_level(GPIO_NUM_13, 0);
        gpio_config_t servo = {};
        servo.pin_bit_mask = (1ULL << 12) | (1ULL << 13);
        servo.mode = GPIO_MODE_OUTPUT;
        ESP_ERROR_CHECK(gpio_config(&servo));
    }

    void InitializeSharedI2c() {
        i2c_master_bus_config_t config = {};
        config.i2c_port = I2C_NUM_0;
        config.sda_io_num = SHARED_I2C_SDA;
        config.scl_io_num = SHARED_I2C_SCL;
        config.clk_source = I2C_CLK_SRC_DEFAULT;
        config.glitch_ignore_cnt = 7;
        config.flags.enable_internal_pullup = true;
        if (i2c_new_master_bus(&config, &shared_i2c_) != ESP_OK) {
            ESP_LOGE(kTag, "Shared I2C unavailable; voice/network remain independent");
            return;
        }
        ESP_LOGI(kTag, "Single shared I2C bus SDA1 SCL2: OLED + PAJ7620U2");
    }

    void InitializeDisplay() {
        if (!shared_i2c_)
            return;
        uint8_t address = 0;
        for (uint8_t candidate : {0x3c, 0x3d}) {
            if (i2c_master_probe(shared_i2c_, candidate, 50) == ESP_OK) {
                address = candidate;
                break;
            }
        }
        if (!address) {
            ESP_LOGW(kTag, "OLED absent, continuing without display");
            return;
        }
        esp_lcd_panel_io_i2c_config_t io_config = {};
        io_config.dev_addr = address;
        io_config.scl_speed_hz = 100000;
        io_config.control_phase_bytes = 1;
        io_config.dc_bit_offset = 6;
        io_config.lcd_cmd_bits = 8;
        io_config.lcd_param_bits = 8;
        esp_lcd_panel_io_handle_t io = nullptr;
        if (esp_lcd_new_panel_io_i2c(shared_i2c_, &io_config, &io) != ESP_OK)
            return;
        esp_lcd_panel_handle_t panel = nullptr;
        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = GPIO_NUM_NC;
        panel_config.bits_per_pixel = 1;
        esp_lcd_panel_ssd1306_config_t ssd_config = {};
        ssd_config.height = DISPLAY_HEIGHT;
        panel_config.vendor_config = &ssd_config;
#if CONFIG_OLED_SH1106_128X64
        esp_err_t err = esp_lcd_new_panel_sh1106(io, &panel_config, &panel);
#elif CONFIG_OLED_SSD1306_128X64
        esp_err_t err = esp_lcd_new_panel_ssd1306(io, &panel_config, &panel);
#else
#error "Select a supported 128x64 OLED controller for this board"
#endif
        if (err == ESP_OK)
            err = esp_lcd_panel_reset(panel);
        if (err == ESP_OK)
            err = esp_lcd_panel_init(panel);
        if (err == ESP_OK)
            err = esp_lcd_panel_invert_color(panel, false);
        if (err == ESP_OK)
            err = esp_lcd_panel_disp_on_off(panel, true);
        if (err != ESP_OK) {
            if (panel)
                esp_lcd_panel_del(panel);
            esp_lcd_panel_io_del(io);
            ESP_LOGW(kTag, "OLED init failed; voice/network remain available");
            return;
        }
        // The installed panel is upside down: flip both axes for a 180-degree rotation.
        display_ = new OledDisplay(io, panel, DISPLAY_WIDTH, DISPLAY_HEIGHT, true, true);
        ESP_LOGI(kTag,
                 "OLED 128x64 address=0x%02x (driver selected by build, not address detection)",
                 address);
    }

    ToolResult QueueMovement(int throttle, int steer, int duration) {
        cJSON* result = cJSON_CreateObject();
        if (!result)
            return std::unexpected("Cannot allocate tool result");
        std::string error;
        if (!chassis_.QueueMotion(throttle, steer, duration, error)) {
            cJSON_Delete(result);
            return std::unexpected(error);
        }
        cJSON_AddBoolToObject(result, "queued", true);
        cJSON_AddStringToObject(result, "status", "queued_not_yet_confirmed");
        cJSON_AddNumberToObject(result, "duration_ms", duration);
        cJSON_AddStringToObject(result, "note",
                                "请求已排队；实际状态请查询 self.chassis.get_status");
        // Keep the motion acknowledgement small so it cannot delay local safety speech.
        cJSON_AddStringToObject(result, "transport", chassis_.IsDirect() ? "direct" : "uart");
        return result;
    }

    void InitializeTools() {
        auto& mcp = McpServer::GetInstance();
        // Use the existing nextCursor protocol instead of a single >5KB MQTT response.
        mcp.SetToolsListPayloadLimit(3000);
        for (const auto& action :
             {std::pair{"self.head.shake", 0}, std::pair{"self.head.nod", 1}}) {
            mcp.AddTool(action.first,
                        action.second == 0
                            ? "以已标定的完整幅度灵活摇头，无需指定百分比；一次只执行一个头部动作"
                            : "以已标定的完整幅度利落点头，无需指定百分比；一次只执行一个头部动作",
                        PropertyList({Property("repeats", kPropertyTypeInteger, 1, 1, 2)}),
                        [this, axis = action.second](const PropertyList& p) -> ToolResult {
                            std::string error;
                            if (!head_.QueueAction(axis, 100, p["repeats"].value<int>(), error))
                                return std::unexpected(error);
                            return std::string(
                                "头部动作已排队，并非实际位置确认；查询 self.head.get_status");
                        });
        }
        mcp.AddTool("self.head.stop", "取消头部动作并关闭舵机PWM，释放保持力", PropertyList(),
                    [this](const PropertyList&) -> ToolResult {
                        head_.Stop();
                        return std::string("已请求停止头部动作并释放舵机保持力");
                    });
        mcp.AddTool("self.head.get_status", "查询头部标定、动作状态和指令脉宽；没有实际位置传感器",
                    PropertyList(), [this](const PropertyList&) -> ToolResult {
                        cJSON* result = head_.StatusJson();
                        if (!result)
                            return std::unexpected("Cannot allocate head status");
                        return result;
                    });
        // Tool organization follows upstream ESP-SparkBot; UART framing follows the accepted C3.
        struct MotionTool {
            const char* name;
            const char* description;
            int throttle;
            int steer;
        };
        for (const auto& operation :
             {std::pair{"self.chassis.enable_cliff_protection", "GUARD_ENABLE"},
              std::pair{"self.chassis.confirm_cliff_safe", "GUARD_ACK"}}) {
            mcp.AddTool(operation.first,
                        operation.second == std::string("GUARD_ENABLE")
                            ? "S3直控防跌落始终自动启用，无需用户重复启用；此工具仅兼容旧请求，"
                              "不会解除锁定或运动。应查询状态，未标定或测距异常时保持停车"
                            : "仅在用户明确说确认安全并解锁时，解除当前S3或C3的防跌落方向锁定；要求"
                              "上体控制、停车且两侧"
                              "距离安全。不会运动。查询实际结果；禁止为执行运动自行调用",
                        PropertyList(),
                        [this, command = operation.second](const PropertyList&) -> ToolResult {
                            std::string error;
                            if (!chassis_.QueueGuardCommand(command, error))
                                return std::unexpected(error);
                            return std::string(
                                "保护操作已排队，不会运动；请查询self.chassis.get_status的direct_"
                                "cliff或c3_cliff确认实际结果");
                        });
        }
        const MotionTool tools[] = {
            {"self.chassis.go_forward",
             "让下体前进，单次最长10秒；按用户指定秒数设置duration_ms（10秒=10000）；到时自动停车，"
             "手机接管、未连接或停车锁定时不执行",
             1, 0},
            {"self.chassis.go_back",
             "让下体后退，单次最长10秒；按用户指定秒数设置duration_ms（10秒=10000）；到时自动停车，"
             "手机接管、未连接或停车锁定时不执行",
             -1, 0},
            {"self.chassis.turn_left", "让下体短时左转；手机接管、未连接或停车锁定时不执行", 0, -1},
            {"self.chassis.turn_right", "让下体短时右转；手机接管、未连接或停车锁定时不执行", 0, 1},
        };
        for (const auto& tool : tools) {
            mcp.AddTool(tool.name, tool.description,
                        PropertyList({Property("speed", kPropertyTypeInteger, 30, 20, 80),
                                      Property("duration_ms", kPropertyTypeInteger, 500, 300,
                                               tool.steer == 0 ? ChassisLink::kMaxStraightDurationMs
                                                               : ChassisLink::kMaxTurnDurationMs)}),
                        [this, throttle = tool.throttle,
                         steer = tool.steer](const PropertyList& p) -> ToolResult {
                            const int speed = p["speed"].value<int>() * 10;
                            return QueueMovement(throttle * speed, steer * speed,
                                                 p["duration_ms"].value<int>());
                        });
        }
        mcp.AddTool("self.chassis.stop", "普通停车：取消当前动作，不新增急停锁定，不夺取手机控制权",
                    PropertyList(), [this](const PropertyList&) -> ToolResult {
                        std::string error;
                        if (!chassis_.Stop(error))
                            return std::unexpected(error);
                        return std::string(
                            "普通停车请求已提交，没有新增锁定；可查询 self.chassis.get_status");
                    });
        mcp.AddTool(
            "self.chassis.emergency_stop",
            "仅当用户明确要求急停或锁定时使用：停止并锁定底盘；普通停车请用self.chassis.stop",
            PropertyList(), [this](const PropertyList&) -> ToolResult {
                std::string error;
                if (!chassis_.EmergencyStop(error))
                    return std::unexpected(error);
                return std::string("急停锁定请求已提交；恢复前需用户明确要求解除锁定");
            });
        mcp.AddTool("self.chassis.resume",
                    "仅当用户明确要求恢复上体控制时解除上体模式的停车锁定；不会立即运动，也不能夺取"
                    "手机模式",
                    PropertyList(), [this](const PropertyList&) -> ToolResult {
                        std::string error;
                        if (!chassis_.Resume(error))
                            return std::unexpected(error);
                        return std::string(
                            "恢复请求已排队，不会立即运动；请查询 self.chassis.get_status 确认");
                    });
        mcp.AddTool(
            "self.chassis.get_status",
            "查询底盘真实路径。回答控制模式必须依据本次返回的control_path_"
            "label，不能凭对话记忆推断。control_"
            "available表示路径可用，不保证保护放行运动；online仅表示C3串口在线，direct_base_"
            "presence"
            "不是下体实物检测。direct_cliff仅适用于S3直控；串口模式请看C3手机页面，不能据此推断"
            "C3保护是否启用",
            PropertyList(), [this](const PropertyList&) -> ToolResult {
                cJSON* status = chassis_.StatusJson();
                if (!status)
                    return std::unexpected("Cannot allocate chassis status");
                return status;
            });
        mcp.AddTool("self.gesture.get_last", "查询上体 PAJ7620U2 在线状态和最近识别的手势",
                    PropertyList(), [this](const PropertyList&) -> ToolResult {
                        cJSON* status = gesture_.StatusJson();
                        if (!status)
                            return std::unexpected("Cannot allocate gesture status");
                        return status;
                    });
    }

public:
    DesktopXiaozhiBoard() : boot_button_(BOOT_BUTTON_GPIO) {
        InitializeSafePins();
        InitializeSharedI2c();
        InitializeDisplay();
        boot_button_.OnClick([this]() {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting)
                EnterWifiConfigMode();
            else
                app.ToggleChatState();
        });
        chassis_.SetProtectionDiagnostics([this]() { return chassis_voice_.Diagnostic(); });
        if (chassis_voice_.Start([this](ProtectionNotice notice) {
                return chassis_.IsProtectionNoticeCurrent(notice);
            }))
            chassis_.SetProtectionNotifier(
                [this](ProtectionNotice notice) { chassis_voice_.Notify(notice); });
        else
            ESP_LOGE(kTag, "Voice guidance task unavailable; motor protection remains active");
        chassis_.Start();
        head_.SetDiagnostics([this]() {
            cJSON* root = cJSON_CreateObject();
            if (!root)
                return root;
            if (cJSON* value = gesture_.StatusJson())
                cJSON_AddItemToObject(root, "gesture", value);
            if (cJSON* value = chassis_.StatusJson())
                cJSON_AddItemToObject(root, "chassis", value);
            if (cJSON* value = head_.StatusJson())
                cJSON_AddItemToObject(root, "head", value);
            cJSON_AddBoolToObject(root, "detect14", gpio_get_level(BODY_PRESENT_GPIO));
            return root;
        });
        head_.SetBoardCommands([this](const std::string& command) {
            std::string error;
            bool ok = false;
            if (command == "CHASSIS_HANDOFF_TEST")
                ok = chassis_.QueueOwnershipTest(error);
            else if (command == "MOTOR_RECOVERY_TEST")
                ok = chassis_.QueueMotorRecoveryTest(error);
            else if (command.rfind("GUARD_", 0) == 0)
                ok = chassis_.QueueGuardCommand(command, error);
            else if (command == "STOP")
                ok = chassis_.Stop(error);
            else if (command == "ESTOP")
                ok = chassis_.EmergencyStop(error);
            else if (command == "RESUME")
                ok = chassis_.Resume(error);
            else if (command == "GPIO_FORWARD_TEST" || command == "GPIO_BACKWARD_TEST")
                ok = chassis_.QueueGpioPair(command == "GPIO_FORWARD_TEST", error);
            else if (command == "GPIO4_TEST" || command == "GPIO5_TEST" ||
                     command == "GPIO6_TEST" || command == "GPIO7_TEST")
                ok = chassis_.QueueGpioProbe(command[4] - '0', error);
            else {
                int throttle = 0, steer = 0;
                int duration_ms = 500;
                if (command == "FORWARD_2S" || command == "BACKWARD_2S" || command == "LEFT_2S" ||
                    command == "RIGHT_2S") {
                    duration_ms = 2000;
                    if (command == "FORWARD_2S")
                        throttle = 300;
                    else if (command == "BACKWARD_2S")
                        throttle = -300;
                    else if (command == "LEFT_2S")
                        steer = -300;
                    else
                        steer = 300;
                } else if (command == "FORWARD")
                    throttle = 300;
                else if (command == "BACKWARD")
                    throttle = -300;
                else if (command == "LEFT_FORWARD") {
                    throttle = 150;
                    steer = 150;
                } else if (command == "LEFT_BACKWARD") {
                    throttle = -150;
                    steer = -150;
                } else if (command == "RIGHT_FORWARD") {
                    throttle = 150;
                    steer = -150;
                } else if (command == "RIGHT_BACKWARD") {
                    throttle = -150;
                    steer = 150;
                } else
                    return std::string("ERROR unknown local command");
                ok = chassis_.QueueMotion(throttle, steer, duration_ms, error);
            }
            return ok ? std::string("QUEUED ") + command : std::string("ERROR ") + error;
        });
        head_.Start();
        InitializeTools();
        if (shared_i2c_)
            gesture_.Start(shared_i2c_, [this](const char* label) {
                if (notification_pending_.exchange(true))
                    return;
                Application::GetInstance().Schedule([this, label]() {
                    GetDisplay()->ShowNotification(label);
                    notification_pending_.store(false);
                });
            });
    }

    AudioCodec* GetAudioCodec() override {
        static DesktopAudioCodec codec;
        return &codec;
    }
    Display* GetDisplay() override { return display_ ? display_ : Board::GetDisplay(); }

    bool AllowCachedMqttAfterOtaFailure() const override { return true; }

    void SetPowerSaveLevel(PowerSaveLevel) override {
        // Bring-up: remove MAX_MODEM sleep as a variable in the observed MQTT write timeouts.
        // This does not change transmit power; revisit idle power after connection acceptance.
        WifiBoard::SetPowerSaveLevel(PowerSaveLevel::PERFORMANCE);
    }

    void SetNetworkEventCallback(NetworkEventCallback callback) override {
        WifiBoard::SetNetworkEventCallback(
            [this, callback = std::move(callback)](NetworkEvent event, const std::string& data) {
                if (event == NetworkEvent::Connected)
                    chassis_.SetNetworkAvailable(true);
                else if (event == NetworkEvent::Disconnected ||
                         event == NetworkEvent::WifiConfigModeEnter)
                    chassis_.SetNetworkAvailable(false);
                if (callback)
                    callback(event, data);
            });
    }

    std::string GetDeviceStatusJson() override {
        cJSON* root = cJSON_Parse(WifiBoard::GetDeviceStatusJson().c_str());
        if (!root)
            root = cJSON_CreateObject();
        if (!root)
            return "{}";
        if (cJSON* chassis = chassis_.StatusJson())
            cJSON_AddItemToObject(root, "chassis", chassis);
        if (cJSON* gesture = gesture_.StatusJson())
            cJSON_AddItemToObject(root, "gesture", gesture);
        if (cJSON* head = head_.StatusJson())
            cJSON_AddItemToObject(root, "head", head);
        cJSON_AddBoolToObject(root, "lower_power_detected", gpio_get_level(BODY_PRESENT_GPIO));
        char* text = cJSON_PrintUnformatted(root);
        std::string result = text ? text : "{}";
        cJSON_free(text);
        cJSON_Delete(root);
        return result;
    }
};

DECLARE_BOARD(DesktopXiaozhiBoard);
