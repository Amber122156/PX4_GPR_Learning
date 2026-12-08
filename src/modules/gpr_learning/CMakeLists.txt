px4_add_module(
	MODULE modules__gpr_learning
	MAIN gpr_learning
	STACK_MAIN
		2048
	COMPILE_FLAGS
		${MAX_CUSTOM_OPT_LEVEL}
	SRCS
		GPRLearning.cpp
		GPRLearning.hpp
		PhaseTracker.cpp
		PhaseTracker.hpp
		RcApplySwitch.hpp
	MODULE_CONFIG
		module.yaml
	DEPENDS
		px4_work_queue
		gpr_compensation
)
