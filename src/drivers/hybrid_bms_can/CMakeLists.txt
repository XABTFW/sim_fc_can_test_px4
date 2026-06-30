############################################################################
#
#   Copyright (c) 2026 PX4 Development Team. All rights reserved.
#
############################################################################

px4_add_module(
	MODULE drivers__hybrid_bms_can
	MAIN hybrid_bms_can
	SRCS
		hybrid_bms_can.cpp
		hybrid_bms_can_main.cpp
	DEPENDS
		px4_work_queue
)
