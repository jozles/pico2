#ifndef TEST_CPLD_H
#define TEST_CPLD_H

void cpld_reset(void);      // clear pulse: CPLD counter back to position 0
void cpld_scan(void);       // clock pulses for one full scan of the CPLD chain

#endif // TEST_CPLD_H
