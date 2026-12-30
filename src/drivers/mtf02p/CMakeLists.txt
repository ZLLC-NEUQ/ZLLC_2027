px4_add_module(
	MODULE drivers__mtf02p
	MAIN mtf02p
	SRCS mtf02p.cpp
	DEPENDS
		px4_work_queue
		rc
	MODULE_CONFIG module.yaml
)
