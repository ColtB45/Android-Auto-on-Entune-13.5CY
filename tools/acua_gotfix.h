/* acua_gotfix: repair libacua.so's PLT after a dlopen().
 *
 * libacua.so has no section headers.  When it is dlopen()ed the QNX 6.5
 * loader leaves every R_ARM_JUMP_SLOT entry pointing at the resolver
 * trampoline, so the first call through any PLT stub jumps to address 0
 * and the process dies with "Memory fault".  (Loaded as a DT_NEEDED
 * dependency at process start the same library works, which is why
 * kingdom.exe and vehicle.exe are fine.)
 *
 * acua_gotfix_apply() walks the generated relocation table, resolves each
 * symbol through dlsym() and writes the real address into the GOT slot.
 */
#ifndef ACUA_GOTFIX_H
#define ACUA_GOTFIX_H

typedef struct {
    unsigned    got;    /* vaddr of the GOT slot, relative to load base */
    const char *name;   /* dynamic symbol name */
} acua_got_slot;

extern const acua_got_slot acua_got_slots[];
extern const unsigned      acua_got_slot_count;

/* handle: result of dlopen("libacua.so"), base: its load address.
 * Returns the number of slots patched, or -1 on bad arguments. */
int acua_gotfix_apply(void *handle, unsigned base);

#endif /* ACUA_GOTFIX_H */