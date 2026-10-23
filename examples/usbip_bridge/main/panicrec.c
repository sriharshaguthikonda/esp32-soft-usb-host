// Panic record in RTC memory: the board has no UART broken out, so the IDF panic report is lost.
// esp_panic_handler is wrapped with --wrap: before the normal handling we save the reason, the exception
// registers and a chunk of the stack; after the reboot the "panic" command shows them
// (decode the addresses with addr2line against the ELF of the same build).
#include <string.h>
#include <stdint.h>
#include "esp_attr.h"
#include "esp_private/panic_internal.h"
#include "riscv/rvruntime-frames.h"
#include "netlog.h"

#define PR_MAGIC 0x50414E43 // "PANC"
#define PR_STACK 64

typedef struct {
    uint32_t magic;
    uint32_t mepc, ra, sp, mcause, mtval;
    uint32_t a0, a1, a2, a3;
    uint32_t stack[PR_STACK];
    char reason[64];
    char desc[32];
} panic_rec_t;

static RTC_NOINIT_ATTR panic_rec_t s_pr;

void __real_esp_panic_handler(panic_info_t *info);

static void IRAM_ATTR copy_str(char *dst, const char *src, int n)
{
    int i = 0;
    if (src) {
        for (; i < n - 1 && src[i]; i++) {
            dst[i] = src[i];
        }
    }
    dst[i] = 0;
}

void IRAM_ATTR __wrap_esp_panic_handler(panic_info_t *info)
{
    s_pr.magic = 0;
    copy_str(s_pr.reason, info->reason, sizeof(s_pr.reason));
    copy_str(s_pr.desc, info->description, sizeof(s_pr.desc));
    const RvExcFrame *f = info->frame;
    if (f) {
        s_pr.mepc = f->mepc;
        s_pr.ra = f->ra;
        s_pr.sp = f->sp;
        s_pr.mcause = f->mcause;
        s_pr.mtval = f->mtval;
        s_pr.a0 = f->a0;
        s_pr.a1 = f->a1;
        s_pr.a2 = f->a2;
        s_pr.a3 = f->a3;
        // read the stack only if the pointer looks like C3 internal RAM
        uint32_t sp = f->sp;
        if (sp >= 0x3FC80000 && sp + PR_STACK * 4 <= 0x3FCE0000 && !(sp & 3)) {
            memcpy(s_pr.stack, (const void *)sp, sizeof(s_pr.stack));
        } else {
            memset(s_pr.stack, 0, sizeof(s_pr.stack));
        }
    }
    s_pr.magic = PR_MAGIC;
    __real_esp_panic_handler(info);
}

static void cmd_panic(int argc, char **argv)
{
    if (s_pr.magic != PR_MAGIC) {
        con_printf("no panic recorded\r\n");
        return;
    }
    con_printf("panic: %s (%s)\r\n", s_pr.reason, s_pr.desc);
    con_printf("MEPC %08lx RA %08lx SP %08lx MCAUSE %08lx MTVAL %08lx\r\n", (unsigned long)s_pr.mepc,
               (unsigned long)s_pr.ra, (unsigned long)s_pr.sp, (unsigned long)s_pr.mcause, (unsigned long)s_pr.mtval);
    con_printf("A0 %08lx A1 %08lx A2 %08lx A3 %08lx\r\n", (unsigned long)s_pr.a0, (unsigned long)s_pr.a1,
               (unsigned long)s_pr.a2, (unsigned long)s_pr.a3);
    // from the stack - only values that look like code addresses (call chain candidates)
    con_printf("code in stack:");
    for (int i = 0; i < PR_STACK; i++) {
        uint32_t v = s_pr.stack[i];
        if ((v >= 0x42000000 && v < 0x42800000) || (v >= 0x40380000 && v < 0x403E0000)) {
            con_printf(" %08lx", (unsigned long)v);
        }
    }
    con_printf("\r\n");
    if (argc > 1) { // "panic clear"
        s_pr.magic = 0;
    }
}

void panicrec_init(void)
{
    cmd_register("panic", "last panic: reason, registers, stack addresses (panic clear - forget it)", cmd_panic);
}
