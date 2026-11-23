px4_add_library(gpr_compensation
	GprCompensator.cpp
	GprCompensator.hpp
	GprConfig.hpp
	periodic_gpr_model.hpp
)
target_compile_options(gpr_compensation PRIVATE ${MAX_CUSTOM_OPT_LEVEL})
