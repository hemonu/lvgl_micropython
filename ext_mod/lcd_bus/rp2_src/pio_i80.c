#include "pio_i80.h"
#include "lcd_types.h"
#include <stdio.h>
#include "pio_i80.pio.h"

#define DMA_SIZE(bits) ((bits) == 8 ? DMA_SIZE_8 : (bits) == 16 ? DMA_SIZE_16 : DMA_SIZE_32)

// We use state-machine 0 of PIO 0.  Change as needed.
// #define PIO (pio0)
// #define SM 0

// Masks for the FDEBUG register.
uint32_t SM_STALL_MASK; // Sticky stall status bit for our SM.

// Updated later with the loading offset of the PIO program.
PIO pio = NULL;
uint sm = 0;
pio_program_t * program;
uint program_offset = 0;
int dma_chan = -1;
dma_channel_config dma_config;
bool wr_low = true;


enum pio_dma_status_t {
  PIO_DMA_STATUS_IDLE = 0,
  PIO_DMA_STATUS_BUSY = 1,
};
enum pio_dma_status_t pio_dma_status = PIO_DMA_STATUS_IDLE;


// Wait until all pending writes were sent out. Call this
// function before changing the D/C or CS signal such that it 
// doesn't affect in-flight values.
void pio_i80_flush() {
  // Clear the sticky stall status.
  pio->fdebug = SM_STALL_MASK;
  // Wait until the stall flag is up again.
  while (!(pio->fdebug & SM_STALL_MASK)) {;}
}

bool pio_i80_get_ressources_claimed() {
  if (!pio_claim_free_sm_and_add_program(&i80_io_low_program, &pio, &sm, &program_offset)) {
    return false;
  } else {
    dma_chan = dma_claim_unused_channel(false);
  }
  if (dma_chan < 0) {
    LCD_DEBUG_PRINT("DMA channel claim failed\n");
  }
  return true;
}

void pio_i80_DMA_isr() {
  // Clear the interrupt.
  pio_dma_status = PIO_DMA_STATUS_IDLE;
  LCD_DEBUG_PRINT("DMA transfer completed\n");
  dma_hw->ints0 = 1u << dma_chan;
} 

bool pio_i80_init(uint8_t d0_pin, uint8_t bus_width, uint8_t wr_pin, uint32_t freq, bool wr_active_low) {

  // Claim a free PIO and state machine and load the PIO program. 
  // since it's at the begining of the PIO program.
  bool claim_success = false;
  wr_low = wr_active_low;
  if (wr_active_low)
   {
    claim_success = pio_claim_free_sm_and_add_program(&i80_io_low_program, &pio, &sm, &program_offset);
  } else {
    claim_success = pio_claim_free_sm_and_add_program(&i80_io_high_program, &pio, &sm, &program_offset);
  }
  if (claim_success) {
    // Prepare the SM_STALL_MASK now that we know which SM we use.
    SM_STALL_MASK = 1u << (PIO_FDEBUG_TXSTALL_LSB + sm);

    // Associate pins with the PIO.
    pio_gpio_init(pio, wr_pin);
    for (int i = 0; i < bus_width; i++) {
      pio_gpio_init(pio, d0_pin + i);
    }

    // Configure the pins to be outputs.
    pio_sm_set_consecutive_pindirs(pio, sm, wr_pin, 1, true);
    pio_sm_set_consecutive_pindirs(pio, sm, d0_pin, bus_width, true);

    // Configure the state machine.
    pio_sm_config c = i80_io_low_program_get_default_config(program_offset);
    // The pio program declares that a single sideset pin is used.
    // Define it.
    sm_config_set_sideset_pins(&c, wr_pin);
    // The 8 consecutive pins that are used for data outout.
    sm_config_set_out_pins(&c, d0_pin, bus_width);
    // Set clock divider. Value of 1 for max speed.
    sm_config_set_clkdiv_int_frac(&c, clock_get_hz(clk_sys)/freq*2, 0);
    // Make a single 8 words FIFO from the 4 words TX and RX FIFOs.
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);
    // The OSR register shifts to the right, sending the MSB byte
    // first, in a double bytes transfers.
    sm_config_set_out_shift(&c, false, false, 0);
    // Set the SM with the configuration we constructed above.
    // Default mode is single byte.
    pio_sm_init(pio, sm, program_offset, &c);

    // Start the state machine.
    pio_sm_set_enabled(pio, sm, true);

    // Prepare DMA for later use.

    dma_chan = dma_claim_unused_channel(true);
    if (dma_chan > 0) {
      dma_config = dma_channel_get_default_config(dma_chan);
      channel_config_set_transfer_data_size(&dma_config, DMA_SIZE_16);
      channel_config_set_read_increment(&dma_config, true);
      channel_config_set_write_increment(&dma_config, false);
      channel_config_set_dreq(&dma_config, pio_get_dreq(pio, sm, true)); // TX DREQ for pacing
      dma_channel_set_irq0_enabled(dma_chan, true);
      irq_set_exclusive_handler(DMA_IRQ_0, pio_i80_DMA_isr);
      irq_set_enabled(DMA_IRQ_0, true);
    }
    return true;
  } else {
    return false;
  }
}

// Puts a single byte into the PIO TX FIFO.
void pio_i80_write_8(uint8_t value) { 
  while (pio_dma_status != PIO_DMA_STATUS_IDLE) {}
  pio_sm_put_blocking(pio, sm, value); 
}

// Puts a single 16 bit value into the PIO TX FIFO.
void pio_i80_write_16(uint16_t value) { 
  while (pio_dma_status != PIO_DMA_STATUS_IDLE) {}
  pio_sm_put_blocking(pio, sm, value); 
}

// Puts a single 32 bit value into the PIO TX FIFO.
void pio_i80_write_32(uint32_t value) {
  while (pio_dma_status != PIO_DMA_STATUS_IDLE) {}
  pio_sm_put_blocking(pio, sm, value); 
}


// Writes multiple values to the PIO TX FIFO.
// values: pointer to the values to write
// n: number of values to write
// size: 8, 16 or 32 bits per transfer

void pio_i80_multi_write(const void* values, uint32_t n, uint8_t bits, bool swap) {
  // Wait until any previous DMA transfer is done.
  while (pio_dma_status != PIO_DMA_STATUS_IDLE) {}
  if ((n > 8) && (dma_chan > 0)) {
    channel_config_set_read_increment(&dma_config, true);
    channel_config_set_transfer_data_size(&dma_config, DMA_SIZE(bits));
    LCD_DEBUG_PRINT("DMA multi write, address: %x, size: %d, bits: %d, swap: %d\n",values, n, bits, swap);
    //const uint8_t* val = (uint8_t*) (values);
    LCD_DEBUG_PRINT("Values: %02x%02x %02x%02x %02x%02x %02x%02x \n",  val[0], val[1], val[2], val[3], val[4], val[5], val[6], val[7]);
    if (swap) {
      // For 16 and 32 bit bit values, we can use the DMA byte swap feature.
      // For 8 bit values, this has no effect.
      channel_config_set_bswap(&dma_config, true);
    } else {
      channel_config_set_bswap(&dma_config, false);
    }
    dma_channel_configure(
        dma_chan,
        &dma_config,
        &pio->txf[sm],   // Write address (PIO TX FIFO)
        values,          // Read address (source data)
        n,               // Number of transfers
        true             // Start immediately
    );
    pio_dma_status = PIO_DMA_STATUS_BUSY;
    // no wait here, let the DMA ISR handle completion
    // dma_channel_wait_for_finish_blocking(dma_chan);
    // dma_channel_unclaim(dma_chan);
  } else {
    switch(bits) {
      case 8: {
        const uint8_t* buf =  (uint8_t*) (values);
        for (uint32_t i = 0; i < n; i++) {
          pio_sm_put_blocking(pio, sm, buf[i]);
        }
        break;
      }
      case 16: {
        const uint16_t* buf = (uint16_t*) (values);
        for (uint32_t i = 0; i < n; i++) {
          pio_sm_put_blocking(pio, sm, buf[i]);
        }
        break;
      }
      case 32: {
        const uint32_t* buf = (uint32_t*) (values);
        for (uint32_t i = 0; i < n; i++) {
          pio_sm_put_blocking(pio, sm, buf[i]);
        }
        break;
      }
    } 
  }
}

// Repetitive output of same color value.

void pio_i80_multi_write_16(uint16_t value, uint32_t n) {
  // Wait until any previous DMA transfer is done.
  while (pio_dma_status != PIO_DMA_STATUS_IDLE) {}

  if ((n > 8) && (dma_chan > 0)) {
    channel_config_set_read_increment(&dma_config, false);
    channel_config_set_transfer_data_size(&dma_config, DMA_SIZE_16);
    dma_channel_configure(
        dma_chan,
        &dma_config,
        &pio->txf[sm],   // Write address (PIO TX FIFO)
        &value,          // Read address (source data)
        n,               // Number of transfers
        true             // Start immediately
    );
    dma_channel_wait_for_finish_blocking(dma_chan);
    dma_channel_unclaim(dma_chan);
  } else {
    for (uint32_t i = 0; i < n; i++) {
      pio_sm_put_blocking(pio, sm, value);
    }
  }
}

void pio_i80_deinit() {
  if (dma_chan >= 0) {
    dma_channel_unclaim(dma_chan);
    dma_chan = -1;
  }
  if (pio != NULL) {
    pio_sm_set_enabled(pio, sm, false);
    if (wr_low) {
      pio_remove_program_and_unclaim_sm(&i80_io_low_program, pio, sm, program_offset);
    }
    else {
      pio_remove_program_and_unclaim_sm(&i80_io_high_program, pio, sm, program_offset);
    }
    pio = NULL;
  }
}
