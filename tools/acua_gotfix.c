/* acua_gotfix: repair libacua.so's PLT after a dlopen().
 *
 * See acua_gotfix.h for the why.  The short version: the QNX 6.5 loader
 * does not apply libacua.so's R_ARM_JUMP_SLOT relocations when the library
 * is dlopen()ed, so GOT[2] (the lazy resolver) stays 0 and the first call
 * through any PLT stub branches to address 0.
 *
 * We sidestep the PLT completely: resolve every symbol with dlsym() and
 * write the real address straight into the GOT slot.
 */
#include <stdio.h>
#include <dlfcn.h>

#include "acua_gotfix.h"

int acua_gotfix_apply(void *handle, unsigned base)
{
    unsigned i;
    int patched = 0, failed = 0;

    if (!handle || !base)
        return -1;

    for (i = 0; i < acua_got_slot_count; i++) {
        const acua_got_slot *s = &acua_got_slots[i];
        void *addr;
        const char *err;

        dlerror();
        addr = dlsym(handle, s->name);
        err = dlerror();
        if (err || !addr) {
            /* Fall back to the global scope: libacua has no DT_NEEDED, so
             * things like __cxa_free_exception live in a preloaded libcpp. */
            dlerror();
            addr = dlsym(RTLD_DEFAULT, s->name);
            err = dlerror();
        }
        if (err || !addr) {
            if (failed < 12)
                printf("  gotfix: unresolved %s (slot 0x%06x)\n",
                       s->name, s->got);
            failed++;
            continue;
        }
        *(unsigned *)(base + s->got) = (unsigned)addr;
        patched++;
    }

    printf("gotfix: %d patched, %d unresolved, of %u slots\n",
           patched, failed, acua_got_slot_count);
    return patched;
}