# C30D HAL 工程维护约定

本文件适用于整个 `/home/relog/c30d_hal` 工程。修改代码前先阅读并遵守以下约定。

## 工程目标

- 目标芯片：STM32F407VET6，Flash 512 KB，SRAM 128 KB。
- 系统时钟：HSE 25 MHz，SYSCLK 168 MHz，APB1 42 MHz，APB2 84 MHz。
- HAL 时间基准使用 TIM7；FreeRTOS tick 为 1000 Hz。
- 工程使用 STM32 HAL、CMSIS、CMSIS-RTOS2、FreeRTOS 和 `Middlewares/ST/ARM/DSP`。
- 业务行为应与旧标准库工程 `/home/relog/c30d_std` 保持兼容；除非任务明确要求，不修改控制算法、通信协议和参数语义。

## 目录边界

自定义代码只能放在以下三个顶层目录中：

- `01_BSP`：板级外设、传感器、通信、Flash、USB Host 和硬件兼容接口。
- `02_Algorithm`：控制、滤波和数据处理算法。
- `03_Application`：系统初始化、任务创建、车型选择和显示业务。

禁止新增其他自定义顶层目录。CubeMX 生成代码、ST 驱动和第三方中间件继续保留在 `Core`、`Drivers`、`Middlewares` 和 `cmake` 中，不得复制到自定义目录。

## CubeMX 和生成代码

- 不修改 `c30d_hal.ioc`，除非用户明确要求。
- CubeMX 只负责时钟树、RTOS 和中间件基础配置；业务外设由代码初始化。
- 不在 CubeMX 中启用 USB OTG FS 或另行生成 USB Host；当前 USB Host 由 `01_BSP/USB` 完整管理。
- USB 需要严格的 48 MHz 时钟。PLLQ 应为 7；`BSP_EnsureUsbClock48MHz()` 负责兼容检查和修正。
- 对 `Core` 中 CubeMX 生成文件的自定义修改只能放在对应的 `USER CODE BEGIN` / `USER CODE END` 区域。
- 必须保留以下接入点：
  - `main.c`：调用 `BSP_EnsureUsbClock48MHz()` 和 `BSP_Init()`。
  - `freertos.c`：调用 `App_Init()` 和 `App_CreateTasks()`。
  - `stm32f4xx_it.c`：TIM2～TIM5、USART1、USART2、UART5 和 OTG FS 中断入口。
- 不创建自定义 `SysTick_Handler`，不改变 TIM7 HAL tick 链路。
- 不直接修改 `cmake/stm32cubemx/CMakeLists.txt`；新增自定义源文件应加入对应的 `01_BSP`、`02_Algorithm` 或 `03_Application/CMakeLists.txt`。

## 硬件与存储约束

- PWM：TIM1、TIM8、TIM9、TIM10、TIM11。
- 编码器：TIM2、TIM3、TIM4、TIM5。
- 串口：USART1 115200、USART2 9600、UART5 460800。
- IMU：I2C2 上的 MPU6050 或 ICM20948；识别结果决定硬件版本和 PS2 接口类型。
- USB Host：OTG FS，PA11/PA12，使用 HAL HCD。
- 参数区起始地址为 `0x08060000`，使用 Flash Sector 7。
- 链接脚本只给程序分配 384 KB Flash，Sector 7 必须留作参数存储，不得扩展程序区覆盖该扇区。

## 兼容性要求

- 保留现有公共接口和全局协议变量的名称；旧式命名虽然不完全符合新规范，但属于兼容 API，不应仅为美观而批量重命名。
- HAL 句柄统一由 BSP 层声明和导出，不在业务文件中重复定义。
- GPIO 使用 HAL API；PWM 比较值使用 HAL 宏；不得重新引入标准外设库、位带宏或旧启动文件。
- 串口接收统一经过 `HAL_UART_RxCpltCallback()`；中断入口只能有一个定义。
- 毫秒级任务延时优先使用 FreeRTOS；微秒延时使用 BSP 的 DWT 延时实现。
- I2C 兼容接口继续接受旧工程的 8 位设备地址约定，转换逻辑留在 BSP 内部。

## 代码规范

- 所有自定义文本文件使用 UTF-8、LF、文件末尾换行和 4 个空格缩进，禁止 Tab 和行尾空白。
- C 代码格式以根目录 `.uncrustify.cfg` 为准；编辑器基础规则以 `.editorconfig` 为准。
- 格式化命令：

  ```bash
  uncrustify -q -c .uncrustify.cfg --no-backup path/to/file.c
  ```

- 头文件保护宏使用 `C30D_<MODULE>_H` 形式。
- 自定义文件名使用小写加下划线；既有兼容头文件和第三方文件名不强制重命名。
- 新增函数应有明确原型。文件内使用的对象尽量声明为 `static`，未使用的参数显式转换为 `(void)`。
- 控制语句必须使用大括号；不要使用逗号表达式合并多条语句，不要把整个函数压缩成单行。
- 注释统一使用简洁中文，重点说明意图、单位、硬件限制、协议或安全原因；不要逐行翻译代码。
- 禁止中英重复注释、广告横幅、装饰性分隔线、注释掉的大段旧代码和无意义的“入口参数/返回值”模板。
- `Drivers`、`Middlewares` 和 `01_BSP/USB/STM32_USB_Host_Library` 属于上游代码，除修复必要兼容问题外，不做全量格式化。
- `oledfont.h` 包含大量字模数据，只清理文件编码、保护宏和行尾空白，不重排数据表。

## 构建与验收

STM32CubeIDE for VS Code 使用的工具位于：

```bash
export CUBE_BUNDLE_PATH=/home/relog/.local/share/stm32cube/bundles
export PATH=/home/relog/.local/share/stm32cube/bundles/gnu-tools-for-stm32/14.3.1+st.2/bin:/home/relog/.local/share/stm32cube/bundles/ninja/1.13.2+st.1/bin:$PATH
```

每次实质性修改后至少执行：

```bash
cmake --build --preset Debug
cmake --build --preset Release
```

修改 CMake、编译宏、头文件依赖或全局配置后执行全量构建：

```bash
cmake --preset Debug
cmake --build --preset Debug --clean-first
cmake --preset Release
cmake --build --preset Release --clean-first
```

提交结果前必须确认：

- Debug 和 Release 均为 0 warning、0 error。
- 生成 ELF、HEX 和 MAP。
- 程序 Flash 不超过 384 KB，RAM 不超过 128 KB。
- 未产生重复中断入口、重复 HAL 句柄或标准库符号。
- 未修改 `.ioc`，且所有生成文件中的自定义代码仍在 `USER CODE` 区域。
- 行为相关修改应同时说明需要在实物上复测的外设或控制路径；仅编译通过不能替代上电验收。

## 修改原则

- 保持改动聚焦，不顺带修改无关算法或第三方代码。
- 工程没有 Git 元数据，无法依赖 `git diff` 或 `git restore`；修改前应仔细确认范围，避免不可恢复的批量覆盖。
- 删除文件前先确认其未被 CMake、头文件或符号引用。存在不确定性时保留文件并报告，不猜测删除。
- 不使用破坏性命令清理整个工程或构建目录；构建清理由 CMake preset 的 `--clean-first` 完成。
