/* Based on GCC ARM embedded samples.
   Defines the following symbols for use by code:
    __exidx_start
    __exidx_end
    __etext
    __data_start__
    __preinit_array_start
    __preinit_array_end
    __init_array_start
    __init_array_end
    __fini_array_start
    __fini_array_end
    __data_end__
    __bss_start__
    __bss_end__
    __end__
    end
    __HeapLimit
    __StackLimit
    __StackTop
    __stack (== StackTop)
*/

MEMORY
{
    INCLUDE "pico_flash_region.ld"
    RAM(rwx) : ORIGIN =  0x20000000, LENGTH = 256k
    SCRATCH_X(rwx) : ORIGIN = 0x20040000, LENGTH = 4k
    SCRATCH_Y(rwx) : ORIGIN = 0x20041000, LENGTH = 4k
}

ENTRY(_entry_point)

SECTIONS
{
    /* Second stage bootloader is prepended to the image. It must be 256 bytes big
       and checksummed. It is usually built by the boot_stage2 target
       in the Raspberry Pi Pico SDK
    */

    .flash_begin : {
        __flash_binary_start = .;
    } > FLASH

    .boot2 : {
        __boot2_start__ = .;
        KEEP (*(.boot2))
        __boot2_end__ = .;
    } > FLASH

    ASSERT(__boot2_end__ - __boot2_start__ == 256,
        "ERROR: Pico second stage bootloader must be 256 bytes in size")

    /* The second stage will always enter the image at the start of .text.
       The debugger will use the ELF entry point, which is the _entry_point
       symbol if present, otherwise defaults to start of .text.
       This can be used to transfer control back to the bootrom on debugger
       launches only, to perform proper flash setup.
    */
    .text : {
        __logical_binary_start = .;
        KEEP (*(.vectors))
        KEEP (*(.binary_info_header))
        __binary_info_header_end = .;
        KEEP (*(.reset))
        /* TODO revisit this now memset/memcpy/float in ROM */
        /* bit of a hack right now to exclude all floating point and time critical (e.g. memset, memcpy) code from
         * FLASH ... we will include any thing excluded here in .data below by default */
        *(.init)
        /* Pico W support is cold code (LED only): keep it in flash instead of the RAM copy. */
        *pico-sdk/src/rp2_common/pico_cyw43_arch/*.c.o*(.text*)
        *pico-sdk/src/rp2_common/pico_cyw43_driver/*.c.o*(.text*)
        *pico-sdk/src/rp2_common/pico_async_context/*.c.o*(.text*)
        /* Everything listed below runs from RAM. Cold local code (board detection, monitor commands, USB descriptors,
         * morse, serial number) stays in flash, and so do the task paths of uart_bridge, whose ISR paths carry
         * __not_in_flash_func. */
        *(EXCLUDE_FILE(*libgcc.a:
                       *libg.a:
                       *tinyusb/src/*.c.o*
                       *FreeRTOS-Kernel/*.c.o*
                       *pico-sdk/src/*.c.o*
                       *pico-sdk/src/*.S.o*
                       *blackmagic/src/gdb*.c.o*
                       *blackmagic/src/rtt.c.o*
                       *blackmagic/src/hex_utils.c.o*
                       *blackmagic/src/maths_utils.c.o*
                       *blackmagic/src/target/adi*.c.o*
                       *blackmagic/src/target/cortex*.c.o*
                       *blackmagic/src/target/jtag*.c.o*
                       *blackmagic/src/target/target_flash.c.o*
                       *blackmagic/src/target/riscv_adi_dtm.c.o*
                       *blackmagic/src/target/riscv_jtag_dtm.c.o*
                       *bmp_platform/platform.c.o*
                       *bmp_platform/platform_timing.c.o*
                       *bmp_platform/platform_vtref.c.o*
                       *bmp_general/adiv5_swd.c.o*
                       *bmp_general/adiv5_jtag.c.o*
                       *bmp_general/adiv5_write_pacing.c.o*
                       *bmp_general/crc32.c.o*
                       *bmp_general/gdb_if.c.o*
                       *bmp_rtt_swo/*.c.o*
                       *bmp_tap/*.c.o*
                       *target_serial/*.c.o*
                       *src/main.c.o*) .text*)
        *(.fini)
        /* Pull all c'tors into .text */
        *crtbegin.o(.ctors)
        *crtbegin?.o(.ctors)
        *(EXCLUDE_FILE(*crtend?.o *crtend.o) .ctors)
        *(SORT(.ctors.*))
        *(.ctors)
        /* Followed by destructors */
        *crtbegin.o(.dtors)
        *crtbegin?.o(.dtors)
        *(EXCLUDE_FILE(*crtend?.o *crtend.o) .dtors)
        *(SORT(.dtors.*))
        *(.dtors)

        *(.eh_frame*)
        . = ALIGN(4);
    } > FLASH

    .rodata : {
        *cyw43-driver/*.c.o*(.rodata*)
        *pico-sdk/src/rp2_common/pico_cyw43_arch/*.c.o*(.rodata*)
        *pico-sdk/src/rp2_common/pico_cyw43_driver/*.c.o*(.rodata*)
        *pico-sdk/src/rp2_common/pico_async_context/*.c.o*(.rodata*)
        *(EXCLUDE_FILE(*libgcc.a:
                       *libg.a:
                       *tinyusb/src/*.c.o*
                       *FreeRTOS-Kernel/*.c.o*
                       *pico-sdk/src/*.c.o*
                       *pico-sdk/src/*.S.o*
                       *blackmagic/src/gdb*.c.o*
                       *blackmagic/src/rtt.c.o*
                       *blackmagic/src/hex_utils.c.o*
                       *blackmagic/src/maths_utils.c.o*
                       *blackmagic/src/target/adi*.c.o*
                       *blackmagic/src/target/cortex*.c.o*
                       *blackmagic/src/target/jtag*.c.o*
                       *blackmagic/src/target/target_flash.c.o*
                       *blackmagic/src/target/riscv_adi_dtm.c.o*
                       *blackmagic/src/target/riscv_jtag_dtm.c.o*
                       *bmp_platform/platform.c.o*
                       *bmp_platform/platform_timing.c.o*
                       *bmp_platform/platform_vtref.c.o*
                       *bmp_general/adiv5_swd.c.o*
                       *bmp_general/adiv5_jtag.c.o*
                       *bmp_general/adiv5_write_pacing.c.o*
                       *bmp_general/crc32.c.o*
                       *bmp_general/gdb_if.c.o*
                       *bmp_rtt_swo/*.c.o*
                       *bmp_tap/*.c.o*
                       *target_serial/*.c.o*
                       *src/main.c.o*) .rodata*)
        . = ALIGN(4);
        *(SORT_BY_ALIGNMENT(SORT_BY_NAME(.flashdata*)))
        . = ALIGN(4);
    } > FLASH

    .ARM.extab :
    {
        *(.ARM.extab* .gnu.linkonce.armextab.*)
    } > FLASH

    __exidx_start = .;
    .ARM.exidx :
    {
        *(.ARM.exidx* .gnu.linkonce.armexidx.*)
    } > FLASH
    __exidx_end = .;

    /* Machine inspectable binary information */
    . = ALIGN(4);
    __binary_info_start = .;
    .binary_info :
    {
        KEEP(*(.binary_info.keep.*))
        *(.binary_info.*)
    } > FLASH
    __binary_info_end = .;
    . = ALIGN(4);

   .ram_vector_table (NOLOAD): {
        *(.ram_vector_table)
    } > RAM

    .data : {
        __data_start__ = .;
        *(vtable)

        *(.time_critical*)

        /* remaining .text and .rodata; i.e. stuff we exclude above because we want it in RAM */
        *(.text*)
        . = ALIGN(4);
        *(.rodata*)
        . = ALIGN(4);

        *(.data*)

        . = ALIGN(4);
        *(.after_data.*)
        . = ALIGN(4);
        /* preinit data */
        PROVIDE_HIDDEN (__mutex_array_start = .);
        KEEP(*(SORT(.mutex_array.*)))
        KEEP(*(.mutex_array))
        PROVIDE_HIDDEN (__mutex_array_end = .);

        . = ALIGN(4);
        /* preinit data */
        PROVIDE_HIDDEN (__preinit_array_start = .);
        KEEP(*(SORT(.preinit_array.*)))
        KEEP(*(.preinit_array))
        PROVIDE_HIDDEN (__preinit_array_end = .);

        . = ALIGN(4);
        /* init data */
        PROVIDE_HIDDEN (__init_array_start = .);
        KEEP(*(SORT(.init_array.*)))
        KEEP(*(.init_array))
        PROVIDE_HIDDEN (__init_array_end = .);

        . = ALIGN(4);
        /* finit data */
        PROVIDE_HIDDEN (__fini_array_start = .);
        *(SORT(.fini_array.*))
        *(.fini_array)
        PROVIDE_HIDDEN (__fini_array_end = .);

        *(.jcr)
        . = ALIGN(4);
    } > RAM AT> FLASH

    .tdata : {
        . = ALIGN(4);
        *(.tdata .tdata.* .gnu.linkonce.td.*)
        /* All data end */
        __tdata_end = .;
    } > RAM AT> FLASH
    PROVIDE(__data_end__ = .);

    /* __etext is (for backwards compatibility) the name of the .data init source pointer (...) */
    __etext = LOADADDR(.data);

    .uninitialized_data (NOLOAD): {
        . = ALIGN(4);
        *(.uninitialized_data*)
    } > RAM

    /* Start and end symbols must be word-aligned */
    .scratch_x : {
        __scratch_x_start__ = .;
        *(.scratch_x.*)
        . = ALIGN(4);
        __scratch_x_end__ = .;
    } > SCRATCH_X AT > FLASH
    __scratch_x_source__ = LOADADDR(.scratch_x);

    .scratch_y : {
        __scratch_y_start__ = .;
        *(.scratch_y.*)
        . = ALIGN(4);
        __scratch_y_end__ = .;
    } > SCRATCH_Y AT > FLASH
    __scratch_y_source__ = LOADADDR(.scratch_y);

    .tbss (NOLOAD) : {
        . = ALIGN(4);
        __bss_start__ = .;
        __tls_base = .;
        *(.tbss .tbss.* .gnu.linkonce.tb.*)
        *(.tcommon)
        __tls_end = .;
    } > RAM

    .bss  : {
        . = ALIGN(4);
        __tbss_end = .;
        *(SORT_BY_ALIGNMENT(SORT_BY_NAME(.bss*)))
        *(COMMON)
        . = ALIGN(4);
        __bss_end__ = .;
    } > RAM

    .heap (NOLOAD):
    {
        __end__ = .;
        end = __end__;
        KEEP(*(.heap*))
    } > RAM
    __HeapLimit = ORIGIN(RAM) + LENGTH(RAM);

    /* .stack*_dummy section doesn't contains any symbols. It is only
     * used for linker to calculate size of stack sections, and assign
     * values to stack symbols later
     *
     * stack1 section may be empty/missing if platform_launch_core1 is not used */

    /* by default we put core 0 stack at the end of scratch Y, so that if core 1
     * stack is not used then all of SCRATCH_X is free.
     */
    .stack1_dummy (NOLOAD):
    {
        KEEP(*(.stack1*))
    } > SCRATCH_X
    .stack_dummy (NOLOAD):
    {
        KEEP(*(.stack*))
    } > SCRATCH_Y

    .flash_end : {
        PROVIDE(__flash_binary_end = .);
    } > FLASH

    /* stack limit is poorly named, but historically is maximum heap ptr */
    __StackLimit = ORIGIN(RAM) + LENGTH(RAM);
    __StackOneTop = ORIGIN(SCRATCH_X) + LENGTH(SCRATCH_X);
    __StackTop = ORIGIN(SCRATCH_Y) + LENGTH(SCRATCH_Y);
    __StackOneBottom = __StackOneTop - SIZEOF(.stack1_dummy);
    __StackBottom = __StackTop - SIZEOF(.stack_dummy);
    PROVIDE(__stack = __StackTop);

    /* Check if data + heap + stack exceeds RAM limit */
    ASSERT(__StackLimit >= __end__, "region RAM overflowed")

    /* Black Magic allocates targets, APs and the flash write buffer from the newlib heap that grows from
       __end__ towards __StackLimit; fail the link instead of discovering the shortage as an OOM on a target. */
    ASSERT(__StackLimit >= __end__ + 8K, "newlib heap headroom below 8 KiB, trim RAM users first")

    ASSERT( __binary_info_header_end - __logical_binary_start <= 256, "Binary info must be in first 256 bytes of the binary")
    /* todo assert on extra code */
}