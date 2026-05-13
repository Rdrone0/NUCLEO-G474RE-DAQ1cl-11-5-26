#ifndef __SD_SPI_H
#define __SD_SPI_H

#include <stdint.h>

/* Returns 0 on success, non-zero on error */
int  SdSpi_Init(void);
int  SdSpi_ReadBlock(uint32_t sector, uint8_t *buf);
/* Multi-block write (CMD25). Falls back to a single-block (CMD24) path
   internally when count == 1. */
int  SdSpi_WriteBlocks(uint32_t sector, const uint8_t *buf, uint32_t count);
int  SdSpi_Sync(void);
uint32_t SdSpi_GetSectorCount(void);

/* Current card status (0 = ready, non-zero = not initialised) */
int  SdSpi_Status(void);

/* Last write failure that exhausted retries. `code` is the negative return
   value (-1..-5), `sector` is the LBA, `retries` is the number of internal
   retries used, `resp_byte` is the raw response byte we read (only meaningful
   for code=-3). All zero if no failure has occurred since SdSpi_Init. */
void SdSpi_GetLastError(int *code, uint32_t *sector, uint32_t *retries, uint8_t *resp_byte);

#endif /* __SD_SPI_H */
