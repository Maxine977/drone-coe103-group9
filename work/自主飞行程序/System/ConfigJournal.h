#ifndef G9_CONFIG_JOURNAL_H
#define G9_CONFIG_JOURNAL_H
#include <stdint.h>
enum { CJ_LEGACY_WORDS=16,CJ_RECORD_SIZE=396,CJ_CONFIG_OFFSET=48,CJ_COMMIT=0xa55a };
#ifdef __cplusplus
extern "C" {
#endif
int CJ_Choose(const uint8_t *a,const uint8_t *b);
uint8_t CJ_Valid(const uint8_t *record);
uint32_t CJ_Generation(const uint8_t *record);
uint8_t CJ_Configuration(const uint8_t *record,uint8_t *config);
void CJ_Prepare(uint8_t *record,uint32_t generation,const uint16_t *legacy,const uint8_t *config);
#ifdef __cplusplus
}
#endif
#endif
