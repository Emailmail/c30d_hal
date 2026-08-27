add_library(C30D_Application OBJECT
    app_tasks.c
    robot_select_init.c
    show.c
    system.c
)

target_link_libraries(C30D_Application PUBLIC stm32cubemx)
