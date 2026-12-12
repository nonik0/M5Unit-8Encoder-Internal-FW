TARGET = rescue
BUILD_DIR = build
ROOT = ..

C_SOURCES = \
main_rescue.c \
$(ROOT)/Core/Src/ws2812.c \
$(ROOT)/Core/Src/system_stm32f0xx.c \
$(wildcard $(ROOT)/Drivers/STM32F0xx_HAL_Driver/Src/*.c)

ASM_SOURCES = ../gcc_build/startup_stm32f030x8.s

PREFIX = arm-none-eabi-
CC = $(PREFIX)gcc
AS = $(PREFIX)gcc -x assembler-with-cpp
CP = $(PREFIX)objcopy
SZ = $(PREFIX)size

MCU = -mcpu=cortex-m0 -mthumb

C_DEFS = -DUSE_HAL_DRIVER -DSTM32F030x8

C_INCLUDES = \
-I$(ROOT)/Core/Inc \
-I$(ROOT)/Drivers/STM32F0xx_HAL_Driver/Inc \
-I$(ROOT)/Drivers/STM32F0xx_HAL_Driver/Inc/Legacy \
-I$(ROOT)/Drivers/CMSIS/Device/ST/STM32F0xx/Include \
-I$(ROOT)/Drivers/CMSIS/Include

OPT = -Os
CFLAGS = $(MCU) $(C_DEFS) $(C_INCLUDES) $(OPT) -Wall -fdata-sections -ffunction-sections -g
LDSCRIPT = STANDALONE.ld
LIBS = -lc -lm -lnosys
LDFLAGS = $(MCU) -specs=nano.specs -T$(LDSCRIPT) $(LIBS) -Wl,-Map=$(BUILD_DIR)/$(TARGET).map,--cref -Wl,--gc-sections

OBJECTS = $(addprefix $(BUILD_DIR)/,$(notdir $(C_SOURCES:.c=.o)))
vpath %.c $(sort $(dir $(C_SOURCES)))
OBJECTS += $(addprefix $(BUILD_DIR)/,$(notdir $(ASM_SOURCES:.s=.o)))
vpath %.s $(sort $(dir $(ASM_SOURCES)))

all: $(BUILD_DIR)/$(TARGET).elf $(BUILD_DIR)/$(TARGET).bin

$(BUILD_DIR)/%.o: %.c Makefile | $(BUILD_DIR)
	$(CC) -c $(CFLAGS) $< -o $@

$(BUILD_DIR)/%.o: %.s Makefile | $(BUILD_DIR)
	$(AS) -c $(CFLAGS) $< -o $@

$(BUILD_DIR)/$(TARGET).elf: $(OBJECTS) Makefile
	$(CC) $(OBJECTS) $(LDFLAGS) -o $@
	$(SZ) $@

$(BUILD_DIR)/%.bin: $(BUILD_DIR)/%.elf | $(BUILD_DIR)
	$(CP) -O binary -S $< $@

$(BUILD_DIR):
	mkdir -p $@

clean:
	rm -rf $(BUILD_DIR)
