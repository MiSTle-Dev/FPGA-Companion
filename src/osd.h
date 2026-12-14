#ifndef OSD_H
#define OSD_H

#include "spi.h"
#include "u8g2.h"

#define OSD_INVISIBLE  0
#define OSD_VISIBLE    (!OSD_INVISIBLE)

extern u8g2_t u8g2;

void osd_init(void);
void osd_enable(char);
int osd_is_visible(void);
// 128x64 bitmap as last sent to the OSD, 8 pages of 128 bytes,
// each byte one vertical column of 8 pixels with the LSB on top
const uint8_t *osd_get_bitmap(void);

#endif // OSD_H
