MEMORY {
  FLASH (rx) : ORIGIN = 0x00400000, LENGTH = 508K     /* the last 4 KB are not for code: the last page holds the settings (hw/flash.h) */
  RAM  (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
}
ENTRY(Reset_Handler)
_estack = ORIGIN(RAM) + LENGTH(RAM);
SECTIONS {
  .text : { KEEP(*(.vectors)) *(.text*) *(.rodata*) . = ALIGN(4); } > FLASH
  _sidata = LOADADDR(.data);
  .data : { . = ALIGN(4); _sdata = .; *(.data*) *(.ramfunc*) . = ALIGN(4); _edata = .; } > RAM AT> FLASH
  ASSERT(LOADADDR(.data) + SIZEOF(.data) <= 0x00470000, "image reaches the settings sector (0x470000)")
  .bss  : { . = ALIGN(4); _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; } > RAM
  . = ALIGN(8);
  PROVIDE(end = .);
  PROVIDE(_end = .);
}
