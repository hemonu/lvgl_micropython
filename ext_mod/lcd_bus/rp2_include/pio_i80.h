// A class for performing the I/O for TFT controllers such
// as ILI9486, using a 8 bit parallel data path. Uses
// the Pico's PIO feature to output the bytes at a rate
// of about 30M bytes/sec.

#pragma once

#include "stdlib.h"
#include "stdint.h"

#include "hardware/pio.h"
#include "hardware/dma.h"
#include "hardware/clocks.h"

    // Check and claim PIO and DMA resources.
    bool pio_i80_get_ressources_claimed();

    // Clock division of 1 yields an output rate of about 60M bytes/sec.
    // For a finer tuning of the timing, add/remove delays in pio_tft.pio.
    bool pio_i80_init(uint8_t d0_pin, uint8_t bus_width, uint8_t wr_pin, uint32_t freq, bool wr_active_low);

    // Wait until all pending writes were sent out. Call this
    // function before changing the D/C signal such that it 
    // doesn't affect in-flight values.
    void pio_i80_flush();

    // Writes a single value.
    void pio_i80_write_8(uint8_t value);
    void pio_i80_write_16(uint16_t value);
    void pio_i80_write_32(uint32_t value);

    // Writes multiple values. More efficient than calling 
    // write() iterativly.
    //
    // Straight forward block output. 
    void pio_i80_multi_write(const void* values, uint32_t n, uint8_t bits, bool swap);
    
    // Repetitive output of same value. For rect fill, etc.
    void pio_i80_multi_write_16(uint16_t value, uint32_t n);

    // De-initialize the PIO and free resources.
    void pio_i80_deinit();