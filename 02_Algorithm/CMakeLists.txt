add_library(C30D_Algorithm OBJECT
    DataScope_DP.c
    balance.c
    filter.c
)

target_link_libraries(C30D_Algorithm PUBLIC stm32cubemx)
