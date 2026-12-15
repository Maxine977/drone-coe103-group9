/* AC6 replacements for the ancient CMSIS core_cm3.c naked-C definitions.
 * Kept in a separate translation unit; AC5 continues to compile vendor CMSIS. */
#include <stdint.h>
#if defined(__clang__)
uint32_t __get_PRIMASK(void) {
    uint32_t value;
    __asm volatile ("mrs %0, primask" : "=r" (value) :: "memory");
    return value;
}
void __set_PRIMASK(uint32_t value) {
    __asm volatile ("msr primask, %0" :: "r" (value) : "memory");
}
#endif
