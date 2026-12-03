
--stack_size=8192
--heap_size=32768
--entry_point=_vectors
__IRQ_STACK_SIZE = 4096;
__FIQ_STACK_SIZE = 256;
__SVC_STACK_SIZE = 256;
__ABORT_STACK_SIZE = 256;
__UNDEFINED_STACK_SIZE = 256;

SECTIONS
{
    .vectors:{} palign(8) > R5F_TCMA_VEC
    GROUP {
        .text.hwi: palign(8)
        .text.cache: palign(8)
        .text.mpu: palign(8)
        .text.boot: palign(8)
        .boardcfg_data   : {} palign(8)
    } > HSM_RAM
    .sysfw_blob : {} palign(8) > HSM_RAM

    GROUP {
        .text:   {} palign(8)
        .const:  {} palign(8)
        .data:   {} palign(8)
        .rodata: {} palign(8)
    } > MCU_MSRAM
    .bss:    {} palign(8) > MCU_MSRAM
    RUN_START(__BSS_START)
    RUN_END(__BSS_END)
    .sysmem: {} palign(8) > MCU_MSRAM
    .stack:  {} palign(8) > MCU_MSRAM
    GROUP {
        .irqstack: {. = . + __IRQ_STACK_SIZE;} align(8)
        RUN_START(__IRQ_STACK_START)
        RUN_END(__IRQ_STACK_END)
        .fiqstack: {. = . + __FIQ_STACK_SIZE;} align(8)
        RUN_START(__FIQ_STACK_START)
        RUN_END(__FIQ_STACK_END)
        .svcstack: {. = . + __SVC_STACK_SIZE;} align(8)
        RUN_START(__SVC_STACK_START)
        RUN_END(__SVC_STACK_END)
        .abortstack: {. = . + __ABORT_STACK_SIZE;} align(8)
        RUN_START(__ABORT_STACK_START)
        RUN_END(__ABORT_STACK_END)
        .undefinedstack: {. = . + __UNDEFINED_STACK_SIZE;} align(8)
        RUN_START(__UNDEFINED_STACK_START)
        RUN_END(__UNDEFINED_STACK_END)
    } > MCU_MSRAM

    .bss.filebuf (NOLOAD) : {} > DDR1
}

MEMORY
{
    R5F_TCMA_VEC : ORIGIN = 0x00000000 , LENGTH = 0x40

    HSM_RAM_VECS: ORIGIN = 0x43C00000 , LENGTH = 0x100
    HSM_RAM  : ORIGIN = 0x43C00100 , LENGTH = 0x3c800 - 0x100


    MCU_MSRAM : ORIGIN = 0x79100000 , LENGTH = 0x80000
    DDR1      (RWIX) : ORIGIN = 0x84000000 , LENGTH = 0x1000000
}
