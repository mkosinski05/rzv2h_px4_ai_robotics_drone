/* generated vector header file - do not edit */
#ifndef VECTOR_DATA_H
#define VECTOR_DATA_H
#ifdef __cplusplus
        extern "C" {
        #endif
/* Number of interrupts allocated */
#ifndef VECTOR_DATA_IRQ_COUNT
#define VECTOR_DATA_IRQ_COUNT    (37)
#endif
/* ISR prototypes */
void gtm_int_isr(void);
void dmac_b_int_isr(void);
void spi_b_eri_isr(void);
void spi_b_tei_isr(void);
void sci_b_uart_eri_isr(void);
void sci_b_uart_rxi_isr(void);
void sci_b_uart_txi_isr(void);
void sci_b_uart_tei_isr(void);
void sci_b_i2c_txi_isr(void);
void sci_b_i2c_tei_isr(void);
void metal_irq_isr_wrapper(void);
void spi_b_rxi_isr(void);
void spi_b_txi_isr(void);

/* Vector table allocations */
#define SPI0_RXI_IRQn          ((IRQn_Type) 353) /* SPI0 RXI (Receive buffer full interrupt) */
#define SPI0_TXI_IRQn          ((IRQn_Type) 354) /* SPI0 TXI (Transmit buffer empty interrupt) */
#ifdef __cplusplus
        }
        #endif
#endif /* VECTOR_DATA_H */
