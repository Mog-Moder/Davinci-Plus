ARM    = arm-none-eabi-
CFLAGS = -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -Os -g -std=gnu99 \
         -Wall -Wextra -Werror -ffunction-sections -fdata-sections \
         -D__SAM4E8E__ -I. -Ihw -isystem vendor/sam -isystem vendor/cmsis

all: davinci.bin

FW = hw/startup.c hw/board.c hw/usb_cdc.c hw/buttons.c hw/lcd.c hw/stepper.c hw/sd.c hw/flash.c hw/fw_main.c settings.c sdcsd.c hotend.c motion.c gcode.c home.c menu.c fat.c job.c msc.c fwimage.c hw/flasher.c

davinci.elf: $(FW) hw/sam4e8e.ld hw/*.h *.h
	$(ARM)gcc $(CFLAGS) -nostartfiles --specs=nano.specs --specs=nosys.specs -Wl,--gc-sections -Wl,-Map=davinci.map -T hw/sam4e8e.ld $(FW) -lm -o $@

# The flasher runs while the flash is erased: it may not refer to anything outside itself.
check-flasher: hw/flasher.c hw/flasher.h hw/flasher_hw.h
	mkdir -p build
	$(ARM)gcc $(CFLAGS) -c hw/flasher.c -o build/flasher.o
	@if $(ARM)nm -u build/flasher.o | grep .; then echo "flasher.c calls into flash"; exit 1; fi
	@if $(ARM)objdump -h build/flasher.o | grep -E ' \.(text|rodata)[^ ]* +0*[1-9a-f]'; then echo "flasher.c has code or data outside .ramfunc"; exit 1; fi

davinci.bin: davinci.elf check-flasher
	$(ARM)objcopy -O binary $< $@
	$(ARM)size davinci.elf

clean:
	rm -rf build *.elf *.map

.PHONY: clean
