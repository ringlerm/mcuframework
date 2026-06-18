/**
 * @file    hal_uart_lpc845.c
 * @brief   HAL UART port implementation for NXP LPC845 (Cortex-M0+).
 *
 * @details Implements the @ref hal_uart.h interface for only 3 of the five USART
 *          peripherals available on the LPC845.
 *
 *          ### Hardware resources used
 *
 *          | Instance     | Base address  | SYSAHBCLKCTRL bit | PRESETCTRL bit | NVIC IRQ |
 *          |--------------|---------------|-------------------|----------------|----------|
 *          | HAL_UART_ID_0 (USART0) | 0x40064000 | 14 | 3 | 3 |
 *          | HAL_UART_ID_1 (USART1) | 0x40068000 | 15 | 4 | 4 |
 *          | HAL_UART_ID_2 (USART2) | 0x4006C000 | 16 | 5 | 5 |
 *
 *          ### Clock architecture (UM11029 §13, §18)
 *
 *
 *          ### Switch matrix note
 *
 *          This file does NOT configure the switch matrix (SWM) or IOCON.
 *          Pin assignment must be done by the application before calling
 *          @ref hal_uart_init, because pin selection is board-specific and
 *          outside the scope of a peripheral driver.
 *
 * @note    This file must only be compiled when TARGET_LPC845 is defined.
 *          A compile-time guard at the top enforces this.
 *
 * @note    Includes only @c "../../target.h".  Never includes LPC845.h
 *          directly.  The device header is pulled in transitively through
 *          target.h as required by the project porting rules.
 *
 * @author  mcuframework contributors
 * @version 1.0.0
 */

/*===========================================================================*
 * Target guard — compile-time enforcement
 *===========================================================================*/

#include "../../target.h"

#ifndef TARGET_LPC845
#error "Este archivo solo debe compilarse con TARGET_LPC845 definido en target.h"
#endif

/*===========================================================================*
 * Includes
 *===========================================================================*/

#include "../../hal/hal_uart.h"
#include "../../lib/circular_queue/circular_queue.h"
#include <stddef.h>
#include <string.h>     /* memset */

/*===========================================================================*
 * Private constants
 *===========================================================================*/

/*===========================================================================*
 * Private constants — SYSCON bit definitions
 * -------------------------------------------------------------------------
 * UM11029 Rev 1.7, Chapter 8 (SYSCON).
 *===========================================================================*/

/**
 * @brief   SYSAHBCLKCTRL bit positions for each USART peripheral.
 *
 * @details UM11029 Table 54 — SYSAHBCLKCTRL bit description:
 *          Bit 14: UART0, Bit 15: UART1, Bit 16: UART2,
 *          Bit 17: UART3, Bit 18: UART4.
 */
static const uint8_t s_clk_bit[HAL_UART_ID_COUNT] =
{
    14u,    /* USART0 */
    15u,    /* USART1 */
    16u,    /* USART2 */
};

/**
 * @brief   PRESETCTRL bit positions for each USART peripheral.
 *
 * @details UM11029 Table 148 — PRESETCTRL bit description:
 *          Bit 3: UART0, Bit 4: UART1, Bit 5: UART2,
 *          Bit 6: UART3, Bit 7: UART4.
 */
static const uint8_t s_rst_bit[HAL_UART_ID_COUNT] =
{
    14u,     /* USART0 */
    15u,     /* USART1 */
    16u,     /* USART2 */
};

/**
 * @brief   NVIC IRQ numbers for each USART peripheral.
 *
 * @details UM11029 Table 108 — NVIC interrupt connections:
 *          UART0_IRQ = 3, UART1_IRQ = 4, UART2_IRQ = 5,
 *          UART3_IRQ = 6, UART4_IRQ = 7.
 */
static const IRQn_Type s_irq[HAL_UART_ID_COUNT] =
{
    USART0_IRQn,    /* HAL_UART_ID_0 */
    USART1_IRQn,    /* HAL_UART_ID_1 */
    USART2_IRQn,    /* HAL_UART_ID_2 */
};

/** @brief Maximum number of UART instances available on the LPC845. */
#define HAL_UART_LPC845_INSTANCE_COUNT  (3u)

/** @brief Oversampling ratio (16× — OSR register value = ratio - 1). */
#define HAL_UART_OSR_VALUE              (15u)   /* 16× oversampling */

/** @brief UARTCLKDIV: divide main clock by 1 before the FRG. */
#define HAL_UART_UARTCLKDIV             (1u)

/*===========================================================================*
 * Private types
 *===========================================================================*/

/**
 * @brief   Internal descriptor for one UART instance.
 *
 * @details Holds the queue control blocks and backing buffers for TX and RX,
 *          a pointer to the hardware peripheral registers, and a flag
 *          indicating whether the instance has been initialised.
 */
typedef struct
{
    USART_Type *    p_regs;         /**< Pointer to hardware register block.  */
    cqueue_t        tx_queue;       /**< TX circular queue control block.     */
    cqueue_t        rx_queue;       /**< RX circular queue control block.     */
    uint8_t         tx_buf[HAL_UART_TX_QUEUE_SIZE]; /**< TX backing store.   */
    uint8_t         rx_buf[HAL_UART_RX_QUEUE_SIZE]; /**< RX backing store.   */
    bool            initialised;    /**< True after successful hal_uart_init. */
} hal_uart_instance_t;

/*===========================================================================*
 * Private storage — static pool of instances
 *===========================================================================*/

/**
 * @brief   Static pool of UART descriptors — one per physical peripheral.
 *
 * @details Zero-initialised at program startup.  Each instance is activated
 *          by @ref hal_uart_init.
 */
static hal_uart_instance_t s_instances[HAL_UART_LPC845_INSTANCE_COUNT];

/**
 * @brief   Register base addresses for each USART peripheral.
 *
 * @details Taken from the LPC845 memory map (UM11029 §2.2):
 *          USART0 = 0x40064000, USART1 = 0x40068000, ...
 *          The CMSIS header defines LPC_USART0 through LPC_USART4 which
 *          resolve to the same values.
 */
static USART_Type * const s_regs[HAL_UART_LPC845_INSTANCE_COUNT] =
{
    USART0,     /* HAL_UART_ID_0 — base 0x40064000 */
    USART1,     /* HAL_UART_ID_1 — base 0x40068000 */
    USART2,     /* HAL_UART_ID_2 — base 0x4006C000 */
};

/*===========================================================================*
 * Private helpers
 *===========================================================================*/

/**
 * @brief   Validate a uart_id and return true if it is in range.
 *
 * @param[in]   uart_id     ID to validate.
 * @return  @c true if valid, @c false otherwise.
 */
static bool is_valid_id(hal_uart_id_t uart_id)
{
    return ((uint32_t)uart_id < (uint32_t)HAL_UART_LPC845_INSTANCE_COUNT);
}
/*===========================================================================*
 * implementacion propia
 *===========================================================================*/












/**
 * @brief   Configure the FRG and BRG for a target baud rate.
 *
 * @details Uses 16× oversampling (OSR = 15) and UARTCLKDIV = 1.
 *
 *          Algorithm (UM11029 §13.3):
 *          1. UARTclk = SystemCoreClock / UARTCLKDIV  (= SystemCoreClock)
 *          2. D = UARTclk / (baud_rate × 16)  — ideal integer divisor
 *          3. BRG = D - 1
 *          4. Fractional adjustment:
 *             FRGDIV  = 0xFF (denominator fixed at 256)
 *             FRGMULT = round(UARTclk * 256 / (baud_rate * 16 * D)) - 256
 *             The FRG output clock = UARTclk * 256 / (256 + FRGMULT)
 *             which is then divided by (BRG+1)*(OSR+1) to yield the baud.
 *
 * @param[in]   baud_rate   Desired baud rate in bps.
 *
 * @retval  HAL_UART_OK   Configuration applied.
 * @retval  HAL_UART_ERR  Baud rate cannot be achieved (clock too low).
 */
static hal_uart_status_t configure_baud(uint32_t baud_rate)
{
    uint32_t uart_clk;
    uint32_t d;
    uint32_t frg_mult;

    if (baud_rate == 0u)
    {
        return HAL_UART_ERR;
    }
/* 

    1. If a fractional value is needed to obtain a particular baud rate, program the fractional
divider. The fractional divider value is the fraction of MULT/DIV. The MULT and DIV
values are programmed in the FRGCTRL register. The DIV value must be
programmed with the fixed value of 256.
FCLK = (FRGINPUTCLK)/(1+(MULT/DIV))
The following rules apply for MULT and DIV:
– Always set DIV to 256 by programming the FRGCTRL register with the value of
0xFF.
– Set the MULT to any value between 0 and 255.
2. In asynchronous mode: Configure the baud rate divider BRGVAL in the USARTn BRG
register. The baud rate divider divides the FCLK clock to create the clock needed to
produce the required baud rate.
baud rate = FCLK/((OSRVAL+1) x (BRGVAL+1)).
BRGVAL = FCLK/((OSRVAL + 1) x baud rate) – 1
(assumes FCLK >= oversample rate x baud rate)
*/

    /*
     * Step 2 — Compute the integer divisor D.
     *
     *          D = uart_clk / (baud_rate * (OSR+1))
     *            = uart_clk / (baud_rate * 16)
     *
     *          D must be >= 1.
     */
    d = uart_clk / (baud_rate * (HAL_UART_OSR_VALUE + 1u));

    if (d == 0u)
    {
        return HAL_UART_ERR;    /* Clock too slow for requested baud rate. */
    }

    /*
     * Step 3 — Configure the FRG.
     *
     *          FRGDIV  = 0xFF  → denominator = 256 (fixed by design).
     *          FRGMULT = M     → FRG output = uart_clk * 256 / (256 + M).
     *
     *          We want FRG output such that:
     *              FRG_out / ((BRG+1) * (OSR+1)) = baud_rate
     *          ⟹  FRG_out = baud_rate * d * 16
     *
     *          From FRG_out = uart_clk * 256 / (256 + M):
     *              256 + M = uart_clk * 256 / FRG_out
     *              M = (uart_clk * 256 / (baud_rate * d * 16)) - 256
     *
     *          Using integer arithmetic (no FPU):
     *              numerator   = uart_clk * 256
     *              denominator = baud_rate * d * (OSR+1)
     *              M = numerator / denominator - 256
     *
     *          M must be in [0, 255]; clamp to valid range.
     *
     *          UM11029 Table 68 — UARTFRGDIV, Table 69 — UARTFRGMULT.
     */
    LPC_SYSCON->UARTFRGDIV = 0xFFu;

    frg_mult = ((uart_clk * 256u) / (baud_rate * d * (HAL_UART_OSR_VALUE + 1u)))
               - 256u;

    if (frg_mult > 255u)
    {
        frg_mult = 255u;    /* Clamp — slight baud error, still operational. */
    }

    LPC_SYSCON->UARTFRGMULT = frg_mult;

    /*
     * Step 4 — Write BRG and OSR to every instance that is being initialised.
     *          The caller writes these after calling this function because only
     *          the specific peripheral's registers need updating, not all five.
     *          This function only touches the global SYSCON FRG registers.
     *          BRG and OSR are set per-instance in hal_uart_init.
     */

    return HAL_UART_OK;
}

/**
 * @brief   Build the CFG register value for a given frame configuration.
 *
 * @param[in]   p_config    Desired frame configuration.  NULL → 8N1.
 * @return  32-bit CFG value (without ENABLE bit).
 */
static uint32_t build_cfg(const hal_uart_config_t * p_config)
{
    uint32_t cfg = 0u;

    /* Data bits */
    if (p_config == NULL)
    {
        cfg |= USART_CFG_DATALEN_8;
    }
    else
    {
        switch (p_config->data_bits)
        {
            case HAL_UART_DATABITS_7:
                cfg |= USART_CFG_DATALEN_7;
                break;
            case HAL_UART_DATABITS_9:
                cfg |= USART_CFG_DATALEN_9;
                break;
            case HAL_UART_DATABITS_8: /* fall-through */
            default:
                cfg |= USART_CFG_DATALEN_8;
                break;
        }

        /* Parity */
        switch (p_config->parity)
        {
            case HAL_UART_PARITY_EVEN:
                cfg |= USART_CFG_PARITY_EVEN;
                break;
            case HAL_UART_PARITY_ODD:
                cfg |= USART_CFG_PARITY_ODD;
                break;
            case HAL_UART_PARITY_NONE: /* fall-through */
            default:
                cfg |= USART_CFG_PARITY_NONE;
                break;
        }

        /* Stop bits */
        if (p_config->stop_bits == HAL_UART_STOPBITS_2)
        {
            cfg |= USART_CFG_STOPLEN_2;
        }
        else
        {
            cfg |= USART_CFG_STOPLEN_1;
        }
    }

    return cfg;
}

/**
 * @brief   Common ISR body — called from each USARTx_IRQHandler.
 *
 * @details Handles both RX (RXRDY) and TX (TXRDY) in a single function to
 *          avoid code duplication across the five ISRs.
 *
 *          RX path: reads RXDAT and pushes into rx_queue.
 *          TX path: pops from tx_queue and writes to TXDAT; if queue empties,
 *                   disables the TXRDY interrupt via INTENCLR.
 *
 * @param[in]   idx     Index into s_instances[] (0..4).
 */
static void uart_isr_common(uint32_t idx)
{
    hal_uart_instance_t * const p_inst = &s_instances[idx];
    USART_Type * const          p_regs = p_inst->p_regs;
    uint8_t                     byte;

    /* --- RX path --------------------------------------------------------- */
    if ((p_regs->STAT & USART_STAT_RXRDY) != 0u)
    {
        /*
         * Read RXDAT to clear the RXRDY flag.
         * Bits [8:0] hold the received data; bit8 is valid only for 9-bit
         * frames.  Masking to uint8_t is correct for 7/8-bit frames.
         *
         * If the RX queue is full, the incoming byte is discarded.  This
         * prevents the queue from blocking the ISR; a future version may
         * add an overrun flag.
         */
        byte = (uint8_t)(p_regs->RXDAT & 0xFFu);
        (void)cqueue_push(&p_inst->rx_queue, &byte);
    }

    /* --- TX path --------------------------------------------------------- */
    if ((p_regs->STAT & USART_STAT_TXRDY) != 0u)
    {
        /*
         * Check whether TXRDY interrupt is actually enabled before acting.
         * INTSTAT reflects enabled interrupts only, so reading it avoids
         * a spurious pop when the TXRDY flag fires but the interrupt was
         * already disabled by flush_tx.
         *
         * UM11029 §18.6.7 — INTSTAT: mirrors INTENSET masked with STAT.
         */
        if ((p_regs->INTENSET & USART_INTENSET_TXRDYEN) != 0u)
        {
            if (cqueue_pop(&p_inst->tx_queue, &byte) == CQUEUE_OK)
            {
                /* Write byte to transmit data register. */
                p_regs->TXDAT = (uint32_t)byte;
            }
            else
            {
                /*
                 * Queue is empty — disable TXRDY interrupt.
                 * Writing 1 to INTENCLR bit 2 clears the TXRDYEN bit in
                 * INTENSET without affecting any other interrupt enables.
                 * UM11029 §18.6.4 — INTENCLR.
                 */
                p_regs->INTENCLR = USART_INTENCLR_TXRDYCLR;
            }
        }
    }
}

/*===========================================================================*
 * ISR definitions — one per USART peripheral
 *===========================================================================*/

/**
 * @brief   USART0 interrupt service routine.
 * @note    IRQ number 3 (UM11029 Table 108).
 */
void USART0_IRQHandler(void)
{
    uart_isr_common(0u);
}

/**
 * @brief   USART1 interrupt service routine.
 * @note    IRQ number 4.
 */
void USART1_IRQHandler(void)
{
    uart_isr_common(1u);
}

/**
 * @brief   USART2 interrupt service routine.
 * @note    IRQ number 5.
 */
void USART2_IRQHandler(void)
{
    uart_isr_common(2u);
}

/**
 * @brief   USART3 interrupt service routine.
 * @note    IRQ number 6.
 */
void USART3_IRQHandler(void)
{
    uart_isr_common(3u);
}

/**
 * @brief   USART4 interrupt service routine.
 * @note    IRQ number 7.
 */
void USART4_IRQHandler(void)
{
    uart_isr_common(4u);
}

/*===========================================================================*
 * Public API — implementation
 *===========================================================================*/

hal_uart_status_t hal_uart_init(hal_uart_id_t uart_id, uint32_t baud_rate)
{
    hal_uart_instance_t *   p_inst;
    USART_Type *            p_regs;
    uint32_t                idx;
    hal_uart_status_t       status;
    uint32_t                d;

    if (!is_valid_id(uart_id))
    {
        return HAL_UART_ERR_INVALID_ID;
    }

    idx    = (uint32_t)uart_id;
    p_inst = &s_instances[idx];
    p_regs = s_regs[idx];

    /*
     * Step 1 — Disable NVIC for this USART while reconfiguring.
     *          Prevents spurious interrupts during the reconfiguration window.
     */
    NVIC_DisableIRQ(s_irq[idx]);

    /*
     * Step 2 — Disable the peripheral and clear its interrupt enables.
     *          Writing zero to CFG disables the USART and allows register
     *          writes to BRG, OSR, etc.
     *          UM11029 §18.6.1 — CFG: registers can only be written while
     *          ENABLE = 0.
     */
    p_regs->CFG      = 0u;
    p_regs->INTENCLR = USART_INTENCLR_RXRDYCLR | USART_INTENCLR_TXRDYCLR;

    /*
     * Step 3 — Enable the USART peripheral clock via SYSAHBCLKCTRL.
     *          UM11029 Table 54.
     */
    LPC_SYSCON->SYSAHBCLKCTRL |= (1u << s_clk_bit[idx]);

    /*
     * Step 4 — Assert then deassert reset for the USART peripheral.
     *          UM11029 Table 50 — PRESETCTRL: 0 = reset asserted,
     *                                         1 = reset de-asserted.
     *          Sequence: clear bit (assert reset) → set bit (release reset).
     */
    LPC_SYSCON->PRESETCTRL &= ~(1u << s_rst_bit[idx]);
    LPC_SYSCON->PRESETCTRL |=  (1u << s_rst_bit[idx]);

    /*
     * Step 5 — Configure the global FRG and UARTCLKDIV for the baud rate.
     *          The FRG is shared by all USART instances; this limits mixed
     *          baud rate operation.  An application needing different baud
     *          rates on multiple USARTs must manage the FRG externally.
     */
    status = configure_baud(baud_rate);

    if (status != HAL_UART_OK)
    {
        return status;
    }

    /*
     * Step 6 — Set OSR (oversampling) and BRG (baud rate generator).
     *
     *          OSR register: bits [3:0] = oversampling ratio - 1.
     *          Default reset value is 0xF (16×), which is what we use.
     *          UM11029 §18.6.9 — OSR.
     *
     *          BRG register: bits [15:0] = divisor - 1.
     *          UM11029 §18.6.8 — BRG.
     *
     *          d = MainClock / (baud_rate * (OSR+1)) — recomputed locally
     *          because configure_baud() does not return it.
     */
    p_regs->OSR = HAL_UART_OSR_VALUE;

    d = (SystemCoreClock / HAL_UART_UARTCLKDIV)
        / (baud_rate * (HAL_UART_OSR_VALUE + 1u));

    if (d == 0u)
    {
        d = 1u;     /* Minimum divisor: d=1 → BRG=0. */
    }

    p_regs->BRG = (uint32_t)(d - 1u);

    /*
     * Step 7 — Configure frame format: 8N1 (default).
     *          Build CFG without ENABLE bit; set ENABLE separately after
     *          queues are ready to avoid missing an early RX byte.
     */
    p_regs->CFG = build_cfg(NULL);  /* 8N1, ENABLE=0 */

    /*
     * Step 8 — Initialise (or re-initialise) TX and RX queues.
     */
    p_inst->p_regs = p_regs;

    (void)cqueue_init(&p_inst->tx_queue,
                      p_inst->tx_buf,
                      sizeof(uint8_t),
                      (uint16_t)HAL_UART_TX_QUEUE_SIZE);

    (void)cqueue_init(&p_inst->rx_queue,
                      p_inst->rx_buf,
                      sizeof(uint8_t),
                      (uint16_t)HAL_UART_RX_QUEUE_SIZE);

    /*
     * Step 9 — Enable the peripheral (set ENABLE bit in CFG).
     *          Once ENABLE = 1, the USART begins sampling the RX pin.
     *          UM11029 §18.6.1 — CFG bit 0.
     */
    p_regs->CFG |= USART_CFG_ENABLE;

    /*
     * Step 10 — Enable RXRDY interrupt and set initialised flag.
     *           TXRDY interrupt is left disabled until bytes are pushed.
     */
    p_regs->INTENSET = USART_INTENSET_RXRDYEN;

    p_inst->initialised = true;

    /*
     * Step 11 — Configure and enable NVIC.
     *           Priority 3 (lower than SysTick at 0, giving room for
     *           time-critical ISRs).  Application may override.
     *           Cortex-M0+ supports 4 priority levels (bits [7:6] only).
     */
    NVIC_SetPriority(s_irq[idx], 3u);
    NVIC_EnableIRQ(s_irq[idx]);

    return HAL_UART_OK;
}

/* -------------------------------------------------------------------------- */

hal_uart_status_t hal_uart_set_config(hal_uart_id_t           uart_id,
                                       const hal_uart_config_t * p_config)
{
    hal_uart_instance_t *   p_inst;
    USART_Type *            p_regs;
    uint32_t                idx;
    uint32_t                cfg;

    if (!is_valid_id(uart_id))
    {
        return HAL_UART_ERR_INVALID_ID;
    }

    idx    = (uint32_t)uart_id;
    p_inst = &s_instances[idx];

    if (!p_inst->initialised)
    {
        return HAL_UART_ERR_NOT_INIT;
    }

    if (p_config == NULL)
    {
        return HAL_UART_ERR_NULL_PTR;
    }

    p_regs = p_inst->p_regs;

    /*
     * To change frame format, the peripheral must be disabled (ENABLE = 0).
     * UM11029 §18.6.1: registers other than STAT, INTENSET, INTENCLR, TXDAT
     * must not be written while ENABLE = 1.
     *
     * Sequence:
     *   1. Wait for TX to be idle (shift register empty).
     *   2. Disable NVIC to prevent re-entrant ISR during reconfiguration.
     *   3. Clear ENABLE.
     *   4. Write new CFG (without ENABLE).
     *   5. Re-enable peripheral.
     *   6. Re-enable NVIC.
     */

    /* Wait for TX idle (TXIDLE bit in STAT). */
    while ((p_regs->STAT & USART_STAT_TXIDLE) == 0u)
    {
        /* spin */
    }

    NVIC_DisableIRQ(s_irq[idx]);

    /* Preserve ENABLE=0, rewrite CFG with new format. */
    cfg = build_cfg(p_config);
    p_regs->CFG = cfg;              /* ENABLE=0, new format bits. */
    p_regs->CFG = cfg | USART_CFG_ENABLE;

    NVIC_EnableIRQ(s_irq[idx]);

    return HAL_UART_OK;
}

/* -------------------------------------------------------------------------- */

hal_uart_status_t hal_uart_write_byte(hal_uart_id_t uart_id, uint8_t byte)
{
    hal_uart_instance_t *   p_inst;
    cqueue_status_t         q_status;
    uint32_t                idx;

    if (!is_valid_id(uart_id))
    {
        return HAL_UART_ERR_INVALID_ID;
    }

    idx    = (uint32_t)uart_id;
    p_inst = &s_instances[idx];

    if (!p_inst->initialised)
    {
        return HAL_UART_ERR_NOT_INIT;
    }

    /*
     * Push byte into TX queue.
     * cqueue_push is protected by CQUEUE_ENTER_CRITICAL / EXIT_CRITICAL
     * internally, so it is safe to call from main-loop context while the
     * TXRDY ISR may also be accessing the queue.
     */
    q_status = cqueue_push(&p_inst->tx_queue, &byte);

    if (q_status == CQUEUE_FULL)
    {
        return HAL_UART_ERR_TX_FULL;
    }

    /*
     * Enable TXRDY interrupt so the ISR can drain the queue.
     * Writing 1 to INTENSET bit 2 is idempotent if already enabled.
     * UM11029 §18.6.3 — INTENSET.
     */
    p_inst->p_regs->INTENSET = USART_INTENSET_TXRDYEN;

    return HAL_UART_OK;
}

/* -------------------------------------------------------------------------- */

hal_uart_status_t hal_uart_write_buf(hal_uart_id_t    uart_id,
                                      const uint8_t *  p_data,
                                      uint16_t         length,
                                      uint16_t *       p_written)
{
    hal_uart_instance_t *   p_inst;
    uint32_t                idx;
    uint16_t                i;
    cqueue_status_t         q_status;
    hal_uart_status_t       ret;

    /* Initialise output parameter conservatively. */
    if (p_written != NULL)
    {
        *p_written = 0u;
    }

    if (!is_valid_id(uart_id))
    {
        return HAL_UART_ERR_INVALID_ID;
    }

    idx    = (uint32_t)uart_id;
    p_inst = &s_instances[idx];

    if (!p_inst->initialised)
    {
        return HAL_UART_ERR_NOT_INIT;
    }

    if ((p_data == NULL) || (p_written == NULL))
    {
        return HAL_UART_ERR_NULL_PTR;
    }

    if (length == 0u)
    {
        return HAL_UART_OK;
    }

    ret = HAL_UART_OK;

    for (i = 0u; i < length; i++)
    {
        q_status = cqueue_push(&p_inst->tx_queue, &p_data[i]);

        if (q_status == CQUEUE_FULL)
        {
            if (i == 0u)
            {
                ret = HAL_UART_ERR_TX_FULL;
            }
            else
            {
                ret = HAL_UART_TX_PARTIAL;
            }
            break;
        }
    }

    *p_written = i;

    if (i > 0u)
    {
        /*
         * At least one byte was enqueued — enable TXRDY interrupt.
         */
        p_inst->p_regs->INTENSET = USART_INTENSET_TXRDYEN;
    }

    return ret;
}

/* -------------------------------------------------------------------------- */

hal_uart_status_t hal_uart_read_byte(hal_uart_id_t uart_id, uint8_t * p_byte)
{
    hal_uart_instance_t *   p_inst;
    uint32_t                idx;
    cqueue_status_t         q_status;

    if (!is_valid_id(uart_id))
    {
        return HAL_UART_ERR_INVALID_ID;
    }

    idx    = (uint32_t)uart_id;
    p_inst = &s_instances[idx];

    if (!p_inst->initialised)
    {
        return HAL_UART_ERR_NOT_INIT;
    }

    if (p_byte == NULL)
    {
        return HAL_UART_ERR_NULL_PTR;
    }

    q_status = cqueue_pop(&p_inst->rx_queue, p_byte);

    if (q_status == CQUEUE_EMPTY)
    {
        return HAL_UART_ERR_RX_EMPTY;
    }

    return HAL_UART_OK;
}

/* -------------------------------------------------------------------------- */

hal_uart_status_t hal_uart_read_buf(hal_uart_id_t   uart_id,
                                     uint8_t *       p_buf,
                                     uint16_t        max_length,
                                     uint16_t *      p_read)
{
    hal_uart_instance_t *   p_inst;
    uint32_t                idx;
    uint16_t                i;
    cqueue_status_t         q_status;

    if (p_read != NULL)
    {
        *p_read = 0u;
    }

    if (!is_valid_id(uart_id))
    {
        return HAL_UART_ERR_INVALID_ID;
    }

    idx    = (uint32_t)uart_id;
    p_inst = &s_instances[idx];

    if (!p_inst->initialised)
    {
        return HAL_UART_ERR_NOT_INIT;
    }

    if ((p_buf == NULL) || (p_read == NULL))
    {
        return HAL_UART_ERR_NULL_PTR;
    }

    if (max_length == 0u)
    {
        return HAL_UART_OK;
    }

    for (i = 0u; i < max_length; i++)
    {
        q_status = cqueue_pop(&p_inst->rx_queue, &p_buf[i]);

        if (q_status == CQUEUE_EMPTY)
        {
            break;
        }
    }

    *p_read = i;

    if (i == 0u)
    {
        return HAL_UART_ERR_RX_EMPTY;
    }

    return HAL_UART_OK;
}

/* -------------------------------------------------------------------------- */

uint16_t hal_uart_rx_available(hal_uart_id_t uart_id)
{
    uint32_t idx;

    if (!is_valid_id(uart_id))
    {
        return 0u;
    }

    idx = (uint32_t)uart_id;

    if (!s_instances[idx].initialised)
    {
        return 0u;
    }

    return cqueue_count(&s_instances[idx].rx_queue);
}

/* -------------------------------------------------------------------------- */

uint16_t hal_uart_tx_free(hal_uart_id_t uart_id)
{
    uint32_t    idx;
    uint16_t    count;

    if (!is_valid_id(uart_id))
    {
        return 0u;
    }

    idx = (uint32_t)uart_id;

    if (!s_instances[idx].initialised)
    {
        return 0u;
    }

    count = cqueue_count(&s_instances[idx].tx_queue);

    return (uint16_t)(HAL_UART_TX_QUEUE_SIZE - (uint32_t)count);
}

/* -------------------------------------------------------------------------- */

hal_uart_status_t hal_uart_flush_rx(hal_uart_id_t uart_id)
{
    uint32_t idx;

    if (!is_valid_id(uart_id))
    {
        return HAL_UART_ERR_INVALID_ID;
    }

    idx = (uint32_t)uart_id;

    if (!s_instances[idx].initialised)
    {
        return HAL_UART_ERR_NOT_INIT;
    }

    (void)cqueue_flush(&s_instances[idx].rx_queue);

    return HAL_UART_OK;
}

/* -------------------------------------------------------------------------- */

hal_uart_status_t hal_uart_flush_tx(hal_uart_id_t uart_id)
{
    uint32_t    idx;
    USART_Type * p_regs;

    if (!is_valid_id(uart_id))
    {
        return HAL_UART_ERR_INVALID_ID;
    }

    idx = (uint32_t)uart_id;

    if (!s_instances[idx].initialised)
    {
        return HAL_UART_ERR_NOT_INIT;
    }

    p_regs = s_instances[idx].p_regs;

    /*
     * Disable TXRDY interrupt before flushing the queue to avoid a race
     * condition where the ISR pops a byte from the queue simultaneously
     * with cqueue_flush resetting it.
     *
     * Sequence:
     *   1. Disable TXRDY interrupt (INTENCLR bit 2).
     *   2. Flush TX queue.
     *
     * Note: any byte already in the hardware shift register will still be
     * transmitted completely.  This is by design and documented in
     * hal_uart.h.
     */
    p_regs->INTENCLR = USART_INTENCLR_TXRDYCLR;

    (void)cqueue_flush(&s_instances[idx].tx_queue);

    return HAL_UART_OK;
}
