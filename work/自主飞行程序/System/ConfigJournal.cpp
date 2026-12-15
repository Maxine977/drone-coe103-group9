#include "ConfigJournal.h"
#include "Core/Journal.hpp"
typedef char record_size_must_match[(CJ_RECORD_SIZE==g9::Journal::RecordSize)?1:-1];
int CJ_Choose(const uint8_t *a,const uint8_t *b){return g9::Journal::choose(a,b);}
uint8_t CJ_Valid(const uint8_t *p){return g9::Journal::valid(p)?1:0;}
uint32_t CJ_Generation(const uint8_t *p){return g9::Journal::generation(p);}
uint8_t CJ_Configuration(const uint8_t *p,uint8_t *c){return g9::Journal::configuration(p,c)?1:0;}
void CJ_Prepare(uint8_t *p,uint32_t g,const uint16_t *l,const uint8_t *c){g9::Journal::prepare(p,g,l,c);}
