# PX4 custom UART takeoff example.
px4_add_module(
    MODULE drivers__uart_takeoff
    MAIN uart_takeoff
    SRCS
        uart_takeoff.cpp
)
