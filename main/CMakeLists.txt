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
    INCLUDE_DIRS "." "robot_task" "servo_task" "led_task" "display" "monitor" "command" "voice"
    REQUIRES driver esp_timer i2c_multiplexer mpu9250 i2c_bus ssd1306 cas5600 hardware_driver
)
target_compile_features(${COMPONENT_LIB} PUBLIC cxx_std_17)
