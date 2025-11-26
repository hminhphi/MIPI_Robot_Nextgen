idf_component_register(
    SRCS
        "task_manager.c"
        "app_context.c"
        "main.c"
        "app_messages.c"
        "robot_task/robot_task.cpp"
        "servo_task/servo_task.c"
        "led_task/led_task.c"
        "display/display_task.c"
        "monitor/monitor_task.c"
        "command/commander_task.c"
        "voice/voice_command_task.c"
        "websocket/voice_ws_client.c"
        "ble_server/ble_server_task.c"
    INCLUDE_DIRS "." "robot_task" "servo_task" "led_task" "display" "monitor" "command" "voice" "websocket" "ble_server"
    REQUIRES driver esp_timer i2c_multiplexer mpu9250 bno08x i2c_bus ssd1306 cas5600 hardware_driver esp_websocket_client esp_wifi esp_netif esp_event nvs_flash bt
)
target_compile_features(${COMPONENT_LIB} PUBLIC cxx_std_17)
