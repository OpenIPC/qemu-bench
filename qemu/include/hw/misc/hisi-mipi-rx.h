/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef HW_MISC_HISI_MIPI_RX_H
#define HW_MISC_HISI_MIPI_RX_H

#include "hw/i2c/image-sensor.h"

#define TYPE_HISI_MIPI_RX "hisi-mipi-rx"
OBJECT_DECLARE_SIMPLE_TYPE(HisiMipiRxState, HISI_MIPI_RX)

/* Update detected sizes. Only a complete raster can be handed to VI. */
bool hisi_mipi_rx_frame(HisiMipiRxState *s, const ImageSensorExposure *e);

#endif
