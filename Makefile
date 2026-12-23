# 纯 GCC 编译脚本 (命令行验证用)。Keil 用户直接用 Project.uvprojx 即可。
TOOLCHAIN ?= C:/Program Files (x86)/Arm GNU Toolchain arm-none-eabi/14.2 rel1/bin
CC      := "$(TOOLCHAIN)/arm-none-eabi-gcc"
OBJCOPY := "$(TOOLCHAIN)/arm-none-eabi-objcopy"
SIZE    := "$(TOOLCHAIN)/arm-none-eabi-size"

TARGET  := Build/LineFollower
LDSCRIPT:= GCC/STM32F103C8Tx_FLASH.ld

DEFS    := -DUSE_STDPERIPH_DRIVER -DSTM32F10X_MD
INCS    := -IStart -ISystem -IUser -ILibrary -IHardware
CPU     := -mcpu=cortex-m3 -mthumb

# -Wall -Wextra 全开, 便于尽早发现类型/符号类问题
CFLAGS  := $(CPU) $(DEFS) $(INCS) -Og -g3 -Wall -Wextra -fdata-sections -ffunction-sections
ASFLAGS := $(CPU) $(DEFS) $(INCS) -g3
LDFLAGS := $(CPU) -T$(LDSCRIPT) -Wl,-Map=$(TARGET).map,--cref -Wl,--gc-sections -nostartfiles --specs=nosys.specs --specs=nano.specs

# 注意: C_SRC 里**不能**包含 Start/core_cm3.c。
# 该文件是旧版 CMSIS 的手写内联汇编, 与 GCC 10+ 的内建函数定义冲突,
# 编译时会报 "registers may not be the same -- `strexb r3,r2,[r3]'"。
# core_cm3.h 已用 __builtin / __ASM 提供等价实现, 无需再编译它。
C_SRC   := $(wildcard Library/*.c) $(wildcard System/*.c) $(wildcard Hardware/*.c) $(wildcard User/main.c) $(wildcard User/stm32f10x_it.c) Start/system_stm32f10x.c
ASM_SRC := Start/startup_stm32f10x_md_gcc.S
OBJS    := $(patsubst %.c,Build/%.o,$(C_SRC)) $(patsubst %.S,Build/%.o,$(ASM_SRC))

all: $(TARGET).hex $(TARGET).bin

$(TARGET).elf: $(OBJS)
	@mkdir -p $(dir $@)
	$(CC) $(OBJS) $(LDFLAGS) -Wl,-Map=$(TARGET).map -o $@
	$(SIZE) $@

Build/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) -c $(CFLAGS) $< -o $@

Build/%.o: %.S
	@mkdir -p $(dir $@)
	$(CC) -c $(ASFLAGS) $< -o $@

$(TARGET).hex: $(TARGET).elf
	$(OBJCOPY) -O ihex $< $@

$(TARGET).bin: $(TARGET).elf
	$(OBJCOPY) -O binary $< $@

clean:
	rm -rf Build

.PHONY: all clean
