px4_add_module(
	MODULE drivers__uart_ak
	MAIN uart_ak
	SRCS
		uart_ak.cpp
	DEPENDS
		px4_work_queue
)
